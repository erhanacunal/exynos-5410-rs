//! The text front end: a program as text, made into a [`Builder`]'s values.
//!
//! ```text
//! // The colour transform: the iterated colour scaled and biased by uniforms, packed.
//! let colour = pa0: vec4;           // an input: its registers and type
//! let c = colour * sa0: vec4 + sa4: vec4;
//! pa0 = pack(c);                    // an output
//! ```
//!
//! - **Statements**: `let name = expr;`, and `loc = expr;` an output (`pa`, `sa` or `o` and its
//!   register number). Names may be bound again; a block's go with it.
//! - **Inputs**: `pa4: vec2`, `sa0: float` (`float`, `vec2`, `vec3`, `vec4`, `int`).
//! - **Literals**: a number with a `.` or an exponent is a float (`0.5`, `1e3`), else an
//!   integer (`255`, `0xff00`).
//! - **Operators**, loosest first: `|`, `^`, `&`, `<<` `>>` (`>>` logical; `asr` for the
//!   arithmetic one), `+` `-`, `*` `/` (`/` a product by a reciprocal), unary `-` and `~`
//!   (integers' not), then `.xyzw` swizzles (`.rgba` as well) and `(…)`.
//! - **Calls**: `vec(…)`, `rcp rsq sqrt log2 exp2 fract floor abs normalize sum pack unpack`
//!   (one argument), `min max dot mad mix clamp asr rol add16 sub16 mul16 less`, `sample(coord,
//!   state)` (the state an integer literal), `select(a < b, then, else)`.
//! - **Blocks**: `if a < b { let …; value } else value`: the block is computed only where the
//!   comparison holds; `else`'s value (a name, a literal, a call: no binary operator without
//!   parentheses) is computed before it. Comparisons `<` `<=` `==` `!=`
//!   `>=` `>` of single floats.
//! - `//` comments to the end of the line.

use exynos_5410_usse::{Bank, Cond};

use crate::Error;
use crate::ir::{Builder, Loc, Ty, Value};

/// The most names bound at once.
const MAX_NAMES: usize = 64;

/// `src` as a [`Builder`]'s values and outputs; [`Error::Syntax`] with the byte it is at.
pub fn parse(src: &str) -> Result<Builder, Error> {
    let mut p =
        Parser { src: src.as_bytes(), text: src, at: 0, b: Builder::new(), names: [("", Value(0)); MAX_NAMES], n: 0 };
    p.space();
    while p.at < p.src.len() {
        p.statement()?;
        p.space();
    }
    match p.b.error() {
        Some(e) => Err(e),
        None => Ok(p.b),
    }
}

struct Parser<'s> {
    src: &'s [u8],
    text: &'s str,
    at: usize,
    b: Builder,
    names: [(&'s str, Value); MAX_NAMES],
    n: usize,
}

type R<T> = Result<T, Error>;
type Unary = fn(&mut Builder, Value) -> Value;
type Binary = fn(&mut Builder, Value, Value) -> Value;
type Ternary = fn(&mut Builder, Value, Value, Value) -> Value;

impl<'s> Parser<'s> {
    fn err<T>(&self) -> R<T> {
        Err(Error::Syntax(self.at as u32))
    }

    /// Skips white space and comments.
    fn space(&mut self) {
        loop {
            while self.at < self.src.len() && self.src[self.at].is_ascii_whitespace() {
                self.at += 1;
            }
            if self.src[self.at..].starts_with(b"//") {
                while self.at < self.src.len() && self.src[self.at] != b'\n' {
                    self.at += 1;
                }
            } else {
                return;
            }
        }
    }

    /// Takes `s` if it comes next.
    fn eat(&mut self, s: &str) -> bool {
        self.space();
        let s = s.as_bytes();
        // A word only whole; an operator not as the start of a longer one (`<` of `<<`).
        let word = s[0].is_ascii_alphabetic();
        let next = self.src.get(self.at + s.len()).copied().unwrap_or(b' ');
        let longer = if word {
            next.is_ascii_alphanumeric() || next == b'_'
        } else {
            matches!((s, next), ([b'<'], b'<' | b'=') | ([b'>'], b'>' | b'=') | ([b'='], b'='))
        };
        if self.src[self.at..].starts_with(s) && !longer {
            self.at += s.len();
            true
        } else {
            false
        }
    }

    fn expect(&mut self, s: &str) -> R<()> {
        if self.eat(s) { Ok(()) } else { self.err() }
    }

    /// A name (letters, digits, `_`; not starting with a digit).
    fn ident(&mut self) -> Option<&'s str> {
        self.space();
        let start = self.at;
        if !self.src.get(start).is_some_and(|c| c.is_ascii_alphabetic() || *c == b'_') {
            return None;
        }
        while self.src.get(self.at).is_some_and(|c| c.is_ascii_alphanumeric() || *c == b'_') {
            self.at += 1;
        }
        let text: &'s str = self.text;
        Some(&text[start..self.at])
    }

    /// A register's name: `pa4`, `sa0`, `o1`.
    fn loc(name: &str) -> Option<Loc> {
        let (bank, num) = if let Some(n) = name.strip_prefix("pa") {
            (Bank::Primary, n)
        } else if let Some(n) = name.strip_prefix("sa") {
            (Bank::Secondary, n)
        } else {
            (Bank::Output, name.strip_prefix('o')?)
        };
        if num.is_empty() || !num.bytes().all(|c| c.is_ascii_digit()) {
            return None;
        }
        Some(Loc { bank, reg: num.parse().ok()? })
    }

    fn statement(&mut self) -> R<()> {
        let start = self.at;
        match self.ident() {
            Some("let") => {
                let name = self.ident().ok_or(Error::Syntax(self.at as u32))?;
                self.expect("=")?;
                let v = self.expr()?;
                self.expect(";")?;
                self.bind(name, v)
            }
            Some(name) if Self::loc(name).is_some() && self.eat("=") => {
                let v = self.expr()?;
                self.expect(";")?;
                self.b.output(Self::loc(name).unwrap(), v);
                Ok(())
            }
            _ => {
                self.at = start;
                self.err()
            }
        }
    }

    fn bind(&mut self, name: &'s str, v: Value) -> R<()> {
        if self.n == MAX_NAMES {
            return Err(Error::Full);
        }
        self.names[self.n] = (name, v);
        self.n += 1;
        Ok(())
    }

    /// Binary operators, loosest first: each level's operators and the builder's operation.
    fn expr(&mut self) -> R<Value> {
        self.level(0)
    }

    fn level(&mut self, k: usize) -> R<Value> {
        const LEVELS: [&[(&str, Binary)]; 6] = [
            &[("|", Builder::or)],
            &[("^", Builder::xor)],
            &[("&", Builder::and)],
            &[("<<", Builder::shl), (">>", Builder::shr)],
            &[("+", Builder::add), ("-", Builder::sub)],
            &[("*", Builder::mul), ("/", div)],
        ];
        if k == LEVELS.len() {
            return self.unary();
        }
        let mut a = self.level(k + 1)?;
        'more: loop {
            for &(s, op) in LEVELS[k] {
                if self.eat(s) {
                    let b = self.level(k + 1)?;
                    a = op(&mut self.b, a, b);
                    continue 'more;
                }
            }
            return Ok(a);
        }
    }

    fn unary(&mut self) -> R<Value> {
        if self.eat("-") {
            let v = self.unary()?;
            return Ok(self.b.neg(v));
        }
        if self.eat("~") {
            let v = self.unary()?;
            return Ok(self.b.not(v));
        }
        let mut v = self.primary()?;
        while self.eat(".") {
            let s = self.ident().ok_or(Error::Syntax(self.at as u32))?;
            v = self.b.swizzle(v, s);
        }
        Ok(v)
    }

    fn number(&mut self) -> R<Value> {
        self.space();
        let start = self.at;
        let s = &self.text[start..];
        if let Some(hex) = s.strip_prefix("0x") {
            let len = hex.bytes().take_while(u8::is_ascii_hexdigit).count();
            self.at += 2 + len;
            return match u32::from_str_radix(&hex[..len], 16) {
                Ok(v) => Ok(self.b.int(v)),
                Err(_) => self.err(),
            };
        }
        let mut len = s.bytes().take_while(|c| c.is_ascii_digit() || *c == b'.').count();
        // An exponent.
        if matches!(s.as_bytes().get(len), Some(b'e' | b'E')) {
            len += 1;
            if matches!(s.as_bytes().get(len), Some(b'-' | b'+')) {
                len += 1;
            }
            len += s[len..].bytes().take_while(u8::is_ascii_digit).count();
        }
        let lit = &s[..len];
        self.at += len;
        if lit.contains(['.', 'e', 'E']) {
            match lit.parse::<f32>() {
                Ok(f) => Ok(self.b.float(&[f])),
                Err(_) => Err(Error::Syntax(start as u32)),
            }
        } else {
            match lit.parse::<u32>() {
                Ok(v) => Ok(self.b.int(v)),
                Err(_) => Err(Error::Syntax(start as u32)),
            }
        }
    }

    fn primary(&mut self) -> R<Value> {
        self.space();
        let start = self.at;
        if self.src.get(self.at).is_some_and(u8::is_ascii_digit) {
            return self.number();
        }
        if self.eat("(") {
            let v = self.expr()?;
            self.expect(")")?;
            return Ok(v);
        }
        let Some(name) = self.ident() else { return self.err() };
        if name == "if" {
            return self.block();
        }
        if let Some(loc) = Self::loc(name) {
            self.expect(":")?;
            let ty = match self.ident() {
                Some("float") => Ty::Float(1),
                Some("vec2") => Ty::Float(2),
                Some("vec3") => Ty::Float(3),
                Some("vec4") => Ty::Float(4),
                Some("int") => Ty::Int,
                _ => return self.err(),
            };
            return Ok(self.b.input(loc, ty));
        }
        if self.eat("(") {
            return self.call(name, start);
        }
        match self.names[..self.n].iter().rev().find(|(n, _)| *n == name) {
            Some(&(_, v)) => Ok(v),
            None => Err(Error::Syntax(start as u32)),
        }
    }

    /// The arguments of a call, after its `(`: up to four, to its `)`.
    fn args(&mut self) -> R<([Value; 4], usize)> {
        let mut a = [Value(0); 4];
        let mut n = 0;
        if self.eat(")") {
            return Ok((a, 0));
        }
        loop {
            if n == a.len() {
                return self.err();
            }
            a[n] = self.expr()?;
            n += 1;
            if self.eat(")") {
                return Ok((a, n));
            }
            self.expect(",")?;
        }
    }

    /// A comparison: its condition and its two sides.
    fn comparison(&mut self) -> R<(Cond, Value, Value)> {
        let a = self.expr()?;
        let cond =
            [("<=", Cond::Le), (">=", Cond::Ge), ("==", Cond::Eq), ("!=", Cond::Ne), ("<", Cond::Lt), (">", Cond::Gt)]
                .into_iter()
                .find(|(s, _)| self.eat(s))
                .map(|(_, c)| c);
        let Some(cond) = cond else { return self.err() };
        let b = self.expr()?;
        Ok((cond, a, b))
    }

    fn call(&mut self, name: &str, start: usize) -> R<Value> {
        if name == "select" {
            let (cond, x, y) = self.comparison()?;
            self.expect(",")?;
            let t = self.expr()?;
            self.expect(",")?;
            let e = self.expr()?;
            self.expect(")")?;
            return Ok(self.b.select(cond, x, y, t, e));
        }
        if name == "sample" {
            let coord = self.expr()?;
            self.expect(",")?;
            let s = self.number()?;
            self.expect(")")?;
            let state = match self.b.int_value(s) {
                Some(v) => v,
                None => return Err(Error::Syntax(start as u32)),
            };
            return Ok(self.b.sample2d(coord, state));
        }
        let (a, n) = self.args()?;
        let b = &mut self.b;
        let one: Option<Unary> = match name {
            "rcp" => Some(Builder::rcp),
            "rsq" => Some(Builder::rsq),
            "sqrt" => Some(Builder::sqrt),
            "log2" => Some(Builder::log2),
            "exp2" => Some(Builder::exp2),
            "fract" => Some(Builder::fract),
            "floor" => Some(Builder::floor),
            "abs" => Some(Builder::abs),
            "normalize" => Some(Builder::normalize),
            "sum" => Some(Builder::sum),
            "pack" => Some(Builder::pack_unorm8),
            "unpack" => Some(Builder::unpack_unorm8),
            _ => None,
        };
        let two: Option<Binary> = match name {
            "min" => Some(Builder::min),
            "max" => Some(Builder::max),
            "dot" => Some(Builder::dot),
            "asr" => Some(Builder::asr),
            "rol" => Some(Builder::rol),
            "add16" => Some(Builder::add16),
            "sub16" => Some(Builder::sub16),
            "mul16" => Some(Builder::mul16),
            "less" => Some(Builder::less),
            _ => None,
        };
        let three: Option<Ternary> = match name {
            "mad" => Some(Builder::mad),
            "mix" => Some(Builder::mix),
            "clamp" => Some(Builder::clamp),
            _ => None,
        };
        match (name, n, one, two, three) {
            ("vec", 1..=4, ..) => Ok(b.vec(&a[..n])),
            (_, 1, Some(f), ..) => Ok(f(b, a[0])),
            (_, 2, _, Some(f), _) => Ok(f(b, a[0], a[1])),
            (_, 3, _, _, Some(f)) => Ok(f(b, a[0], a[1], a[2])),
            _ => Err(Error::Syntax(start as u32)),
        }
    }

    /// `if a < b { … } else e`, after the `if`: `else`'s value first (it must be there before
    /// the block), then the block.
    fn block(&mut self) -> R<Value> {
        let (cond, x, y) = self.comparison()?;
        self.expect("{")?;
        let open = self.at;
        // To the block's end.
        let mut depth = 1;
        while depth > 0 {
            match self.src.get(self.at) {
                None => return self.err(),
                Some(b'{') => depth += 1,
                Some(b'}') => depth -= 1,
                Some(b'/') if self.src[self.at..].starts_with(b"//") => {
                    while self.at < self.src.len() && self.src[self.at] != b'\n' {
                        self.at += 1;
                    }
                    continue;
                }
                _ => {}
            }
            self.at += 1;
        }
        self.expect("else")?;
        let otherwise = self.unary()?;
        let end = self.at;
        // The block: its statements, then its value.
        self.at = open;
        self.b.begin_if(cond, x, y);
        let names = self.n;
        loop {
            let at = self.at;
            if self.ident() == Some("let") {
                self.at = at;
                self.statement()?;
            } else {
                self.at = at;
                break;
            }
        }
        let then = self.expr()?;
        self.expect("}")?;
        self.n = names;
        self.at = end;
        Ok(self.b.end_if(then, otherwise))
    }
}

/// a / b: a × 1 / b.
fn div(b: &mut Builder, x: Value, y: Value) -> Value {
    let r = b.rcp(y);
    b.mul(x, r)
}
