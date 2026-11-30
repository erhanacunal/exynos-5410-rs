//! The text form: one instruction a line, `useasm`'s style.
//!
//! ```text
//!     [pred] op[.mod...] operand, operand, ...      ; comment (also //)
//! ```
//!
//! - Predicate: `p0`, `p1`, `p2`, `p3`, `pn`, `!p0`, `!p1`, `!p2`.
//! - A test (`vadd.tlt r0, p1, r2, r4`): a condition `.tgt .tge .teq .tlt .tle .tne` and a
//!   channel select `.c1 .c2 .c3 .andall .orall .perchan` (channel 0 without); the operands
//!   are then the destination (`_` for none), the predicate written (`p0`..`p3`), the sources.
//! - Modifiers: `.skipinv`, `.end`, `.nosched`, `.f2`, `.scale`, `.f32`, `.f16`, `.data`,
//!   `.info`, `.minpack`, `.freep`, `.rpt`*n*.
//! - Registers: `r`*n* temporaries, `o`*n* outputs, `pa`*n* primary and `sa`*n* secondary
//!   attributes, `c`*n* constants, `drc`*n*; `#`*v* an immediate (decimal, `0x` hexadecimal,
//!   or a float with a point or an exponent: `#1.5`, `#-2e-3`).
//! - Source modifiers: `-r0` negate, `|r0|` absolute value, `-|r0|` both, `~r0` or `~#5` the
//!   complement (a bitwise instruction's second source).
//! - Suffixes: a sample coordinate's format (`pa2.f16`, `pa2.c10`), a destination's write mask (`r8.xy`), a vector source's swizzle
//!   (`r0.xxyy`, with `0`, `1`, `2`, `h` for the constants 0, 1, 2, ½), a component
//!   (`r0.y`); a bare swizzle operand (`xyzw`) for `vpck`.
//!
//! - A dual-issue pair: two operations on one line, `first + second` (`vmad4 i0, r2, i1, i2 +
//!   fmul r4, i0.x, i1.x`); the second has no modifiers or predicate of its own. Internal
//!   registers `i0`..`i2`.
//!
//! - Labels: `name:` before an instruction or alone on a line; `br name` and `ba name` in a
//!   program ([`assemble`]); a single line's branch takes `#n` (relative for `br`).
//!
//! - Raw words: `.words w0, w1` in a program ([`assemble`]) is an instruction given as its two
//!   words (decimal or `0x`): an encoding this syntax has no text for (the disassembler
//!   writes what it cannot decode so).
//!
//! [`Inst`] prints in the same form, and what it prints parses back to the same instruction.

use core::fmt;

use crate::encode::{Error, encode};
use crate::isa::{
    Bank, Chan, Cond, Format, Half, Inst, Mods, Op, Operand, Pred, Role, Second, Swizzle, Test,
};

fn bad<T>(what: &'static str) -> Result<T, Error> {
    Err(Error { what, arg: None })
}

/// The most labels a program assembled by [`assemble`] defines.
pub const MAX_LABELS: usize = 64;

/// A program's labels and where the line being parsed is: what a branch's label operand
/// resolves against.
struct Labels<'a> {
    names: [(&'a str, u32); MAX_LABELS],
    count: usize,
    /// The address of the instruction being parsed, in instructions.
    here: u32,
}

impl Labels<'_> {
    fn find(&self, name: &str) -> Option<u32> {
        self.names[..self.count]
            .iter()
            .find(|(n, _)| *n == name)
            .map(|&(_, a)| a)
    }
}

/// A line without its comment, and the label it defines (`loop:` before the instruction, or
/// alone).
fn split_line(line: &str) -> Result<(Option<&str>, &str), Error> {
    let mut s = line;
    if let Some(k) = s.find(';') {
        s = &s[..k];
    }
    if let Some(k) = s.find("//") {
        s = &s[..k];
    }
    let s = s.trim();
    let (head, rest) = split_word(s);
    match head.strip_suffix(':') {
        Some(name) => {
            let mut chars = name.chars();
            let first = chars
                .next()
                .is_some_and(|c| c.is_ascii_alphabetic() || c == '_');
            if !first || !chars.all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '.') {
                return bad("bad label");
            }
            Ok((Some(name), rest))
        }
        None => Ok((None, s)),
    }
}

/// Parses one line: `Ok(None)` for one with no instruction (blank, only a comment, or only a
/// label). A branch to a label needs the program: see [`assemble`]; here its target must be
/// an immediate (`br #-3`).
pub fn parse(line: &str) -> Result<Option<Inst>, Error> {
    parse_in(line, None)
}

fn parse_in(line: &str, labels: Option<&Labels>) -> Result<Option<Inst>, Error> {
    let (_, s) = split_line(line)?;
    if s.is_empty() {
        return Ok(None);
    }
    if raw_words(s).is_some() {
        return bad("`.words`: only in a program (assemble), not an instruction");
    }
    // A dual-issue pair: the second operation after " + ", operands only.
    let Some((first, second)) = s.split_once(" + ") else {
        return parse_one(s, labels).map(Some);
    };
    let mut inst = parse_one(first.trim(), labels)?;
    let other = parse_one(second.trim(), labels)?;
    if other.pred != Pred::None || other.mods != Mods(0) || other.repeat != 0 || other.test.is_some() {
        return bad("the second of a pair takes no modifiers or predicate: the first's are the pair's");
    }
    let mut args = [Operand::imm(0); 4];
    let n = other.op.roles().len();
    if n > args.len() {
        return bad("not an operation of a dual-issue pair");
    }
    args[..n].copy_from_slice(&other.args[..n]);
    inst.second = Some(Second { op: other.op, args });
    Ok(Some(inst))
}

fn parse_one(s: &str, labels: Option<&Labels>) -> Result<Inst, Error> {
    let (mut head, mut rest) = split_word(s);
    let mut pred = Pred::None;
    if let Some(p) = Pred::ALL
        .iter()
        .copied()
        .find(|p| *p != Pred::None && p.name() == head)
    {
        pred = p;
        (head, rest) = split_word(rest);
    }
    let mut parts = head.split('.');
    let name = parts.next().unwrap_or("");
    let op = Op::from_name(name).ok_or(Error {
        what: "unknown instruction",
        arg: None,
    })?;
    let mut inst = Inst::new(op, &[]);
    inst.pred = pred;
    let mut cond = None;
    let mut chan = None;
    for m in parts {
        if let Some(c) = Cond::ALL.iter().find(|c| c.name() == m) {
            if cond.replace(*c).is_some() {
                return bad("one test condition");
            }
        } else if let Some(c) = Chan::ALL[1..].iter().find(|c| c.name() == m) {
            if chan.replace(*c).is_some() {
                return bad("one test channel select");
            }
        } else if let Some(n) = m.strip_prefix("rpt") {
            inst.repeat = n.parse().map_err(|_| Error {
                what: "bad repeat count",
                arg: None,
            })?;
        } else if let Some((flag, _)) = Mods::NAMES.iter().find(|(_, n)| *n == m) {
            inst.mods = inst.mods.with(*flag);
        } else {
            return bad("unknown modifier");
        }
    }
    inst.test = match (cond, chan) {
        (Some(cond), chan) => Some(Test {
            cond,
            chan: chan.unwrap_or(Chan::C0),
        }),
        (None, Some(_)) => return bad("a channel select without a test"),
        (None, None) => None,
    };
    let roles = inst.roles();
    let default_mask = inst.default_mask();
    let mut n = 0;
    let rest = rest.trim();
    if !rest.is_empty() {
        for tok in rest.split(',') {
            if n == roles.len() {
                return bad("too many operands");
            }
            inst.args[n] =
                operand(op, labels, default_mask, roles[n], tok.trim()).map_err(|e| Error {
                    arg: Some(n as u8),
                    ..e
                })?;
            n += 1;
        }
    }
    if n != roles.len() {
        return bad("too few operands");
    }
    Ok(inst)
}

/// A `.words w0, w1` line's two words (`Some(Err)` if it is one, badly written).
fn raw_words(s: &str) -> Option<Result<[u32; 2], Error>> {
    let (head, rest) = split_word(s);
    if head != ".words" {
        return None;
    }
    let mut w = [0u32; 2];
    let mut n = 0;
    for tok in rest.split(',') {
        if n == 2 {
            return Some(bad(".words: two words"));
        }
        match immediate(tok.trim()) {
            Ok(v) => w[n] = v,
            Err(e) => return Some(Err(e)),
        }
        n += 1;
    }
    Some(if n == 2 { Ok(w) } else { bad(".words: two words") })
}

fn split_word(s: &str) -> (&str, &str) {
    match s.find(char::is_whitespace) {
        Some(k) => (&s[..k], s[k..].trim_start()),
        None => (s, ""),
    }
}

fn operand(
    op: Op,
    labels: Option<&Labels>,
    default_mask: u8,
    role: Role,
    tok: &str,
) -> Result<Operand, Error> {
    if role == Role::Target && !tok.starts_with('#') {
        let labels = labels.ok_or(Error {
            what: "a label outside a program (assemble it, or give #n)",
            arg: None,
        })?;
        let target = labels.find(tok).ok_or(Error {
            what: "unknown label",
            arg: None,
        })?;
        // br counts from itself; ba from the program's start.
        let n = if op == Op::Br {
            target.wrapping_sub(labels.here)
        } else {
            target
        };
        return Ok(Operand::imm(n));
    }
    if role == Role::Swizzle {
        let sw = Swizzle::parse(tok).ok_or(Error {
            what: "bad swizzle",
            arg: None,
        })?;
        return Ok(Operand::new(Bank::Swizzle, sw.0 as u32));
    }
    // ~: the complement (a bitwise instruction's second source).
    if let Some(rest) = tok.strip_prefix('~') {
        return Ok(operand(op, labels, default_mask, role, rest.trim_start())?.inv());
    }
    if let Some(v) = tok.strip_prefix('#') {
        // A byte format (`ima16`'s b and c): `#5.u8`.
        if let Some((v, f)) = v.rsplit_once('.')
            && let Some(&format) = Format::BYTES.iter().find(|x| x.name() == f)
        {
            let mut o = Operand::imm(immediate(v.trim())?);
            o.format = format;
            return Ok(o);
        }
        return Ok(Operand::imm(immediate(v.trim())?));
    }
    if tok == "_" {
        return Ok(Operand::discard().mask(default_mask));
    }
    let mut t = tok;
    let mut o = Operand::new(Bank::Temp, 0);
    if let Some(x) = t.strip_prefix('-') {
        o.neg = true;
        t = x.trim_start();
    }
    let (reg, suffix) = if let Some(x) = t.strip_prefix('|') {
        let k = x.find('|').ok_or(Error {
            what: "unclosed |",
            arg: None,
        })?;
        o.abs = true;
        (&x[..k], &x[k + 1..])
    } else {
        match t.find('.') {
            Some(k) => (&t[..k], &t[k..]),
            None => (t, ""),
        }
    };
    let digits = reg.find(|c: char| c.is_ascii_digit()).ok_or(Error {
        what: "bad register",
        arg: None,
    })?;
    let (prefix, num) = reg.split_at(digits);
    o.bank = match prefix {
        "r" => Bank::Temp,
        "o" => Bank::Output,
        "pa" => Bank::Primary,
        "sa" => Bank::Secondary,
        "c" => Bank::Const,
        "drc" => Bank::Drc,
        "p" => Bank::Pred,
        "i" => Bank::Internal,
        _ => return bad("bad register"),
    };
    o.num = num.parse().map_err(|_| Error {
        what: "bad register number",
        arg: None,
    })?;
    let suffix = match suffix.strip_prefix('.') {
        Some(x) => x,
        None if suffix.is_empty() => "",
        None => return bad("junk after the register"),
    };
    match role {
        Role::Dest => {
            o.mask = if suffix.is_empty() {
                default_mask
            } else {
                mask(suffix)?
            };
        }
        Role::VecSrc if !suffix.is_empty() => {
            o.swizzle = Swizzle::parse(suffix).ok_or(Error {
                what: "bad swizzle",
                arg: None,
            })?;
        }
        Role::CompSrc if !suffix.is_empty() => {
            o.comp = match suffix {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                "w" => 3,
                _ => return bad("bad component"),
            };
        }
        Role::HalfSrc if !suffix.is_empty() => {
            o.half = match suffix {
                "lo" => Half::Lo,
                "hi" => Half::Hi,
                _ => return bad("bad half (lo or hi)"),
            };
        }
        Role::Src if !suffix.is_empty() => {
            // A format, then (a byte's) half: `r2.u8.hi`; or a half alone (an error to encode).
            let (f, h) = match suffix.split_once('.') {
                Some((f, h)) => (f, Some(h)),
                None if matches!(suffix, "lo" | "hi") => ("", Some(suffix)),
                None => (suffix, None),
            };
            o.format = match f {
                "" => Format::F32,
                "f16" => Format::F16,
                "c10" => Format::C10,
                "u8" => Format::U8,
                "s8" => Format::S8,
                "o8" => Format::O8,
                _ => return bad("bad format (f16, c10, u8, s8 or o8)"),
            };
            o.half = match h {
                None => Half::Whole,
                Some("lo") => Half::Lo,
                Some("hi") => Half::Hi,
                Some(_) => return bad("bad byte (lo or hi)"),
            };
        }
        _ if !suffix.is_empty() => return bad("no suffix here"),
        _ => {}
    }
    Ok(o)
}

fn mask(s: &str) -> Result<u8, Error> {
    let mut m = 0u8;
    let mut last = -1i32;
    for c in s.bytes() {
        let k = match c {
            b'x' => 0,
            b'y' => 1,
            b'z' => 2,
            b'w' => 3,
            _ => return bad("bad write mask"),
        };
        if k <= last {
            return bad("write mask: x, y, z, w in order");
        }
        last = k;
        m |= 1 << k;
    }
    Ok(m)
}

fn immediate(v: &str) -> Result<u32, Error> {
    let e = Error {
        what: "bad immediate",
        arg: None,
    };
    let (neg, digits) = match v.strip_prefix('-') {
        Some(x) => (true, x),
        None => (false, v),
    };
    let bits = if let Some(h) = digits.strip_prefix("0x").or(digits.strip_prefix("0X")) {
        u32::from_str_radix(h, 16).map_err(|_| e)?
    } else if digits.contains(['.', 'e', 'E']) || digits == "inf" {
        let f: f32 = digits.parse().map_err(|_| e)?;
        return Ok(if neg { (-f).to_bits() } else { f.to_bits() });
    } else {
        digits.parse::<u32>().map_err(|_| e)?
    };
    Ok(if neg { bits.wrapping_neg() } else { bits })
}

/// Where in a program an instruction failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AsmError {
    /// The line, from 1.
    pub line: usize,
    pub error: Error,
}

/// Assembles a program, one instruction a line, into `out`; returns the words written.
/// Labels (`name:`, at most [`MAX_LABELS`]) name the address of the next instruction, in
/// instructions from the program's start; a branch may name one before or after it.
pub fn assemble(src: &str, out: &mut [u32]) -> Result<usize, AsmError> {
    // First the labels' addresses.
    let mut labels = Labels {
        names: [("", 0); MAX_LABELS],
        count: 0,
        here: 0,
    };
    let mut here = 0;
    for (k, line) in src.lines().enumerate() {
        let fail = |what| AsmError {
            line: k + 1,
            error: Error { what, arg: None },
        };
        let (label, rest) = split_line(line).map_err(|error| AsmError { line: k + 1, error })?;
        if let Some(name) = label {
            if labels.find(name).is_some() {
                return Err(fail("label defined twice"));
            }
            if labels.count == MAX_LABELS {
                return Err(fail("too many labels"));
            }
            labels.names[labels.count] = (name, here);
            labels.count += 1;
        }
        if !rest.is_empty() {
            here += 1;
        }
    }
    let mut n = 0;
    for (k, line) in src.lines().enumerate() {
        let fail = |error| AsmError { line: k + 1, error };
        labels.here = (n / 2) as u32;
        let (_, rest) = split_line(line).map_err(fail)?;
        let words = match raw_words(rest) {
            Some(w) => Some(w.map_err(fail)?),
            None => match parse_in(line, Some(&labels)).map_err(fail)? {
                Some(inst) => Some(encode(&inst).map_err(fail)?),
                None => None,
            },
        };
        if let Some(w) = words {
            if n + 2 > out.len() {
                return Err(fail(Error {
                    what: "program too long for the buffer",
                    arg: None,
                }));
            }
            out[n..n + 2].copy_from_slice(&w);
            n += 2;
        }
    }
    Ok(n)
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self.arg {
            Some(a) => write!(f, "operand {}: {}", a + 1, self.what),
            None => f.write_str(self.what),
        }
    }
}

impl fmt::Display for AsmError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "line {}: {}", self.line, self.error)
    }
}

impl fmt::Display for Swizzle {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        for i in 0..4 {
            let c = Swizzle::CHARS[self.lane(i) as usize];
            fmt::Write::write_char(f, c as char)?;
        }
        Ok(())
    }
}

impl fmt::Display for Inst {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        fmt_inst(self, f, None)
    }
}

/// An instruction's text; `label`: a branch's target written as the label `l`*n* (the
/// disassembler's) instead of `#n`.
pub(crate) fn fmt_inst(i: &Inst, f: &mut fmt::Formatter, label: Option<u32>) -> fmt::Result {
    if i.pred != Pred::None {
        write!(f, "{} ", i.pred.name())?;
    }
    f.write_str(i.op.name())?;
    for (m, name) in Mods::NAMES {
        if i.mods.has(m) && m != Mods::END {
            write!(f, ".{name}")?;
        }
    }
    if let Some(t) = i.test {
        write!(f, ".{}", t.cond.name())?;
        if t.chan != Chan::C0 {
            write!(f, ".{}", t.chan.name())?;
        }
    }
    if i.repeat != 0 {
        write!(f, ".rpt{}", i.repeat)?;
    }
    if i.mods.has(Mods::END) {
        f.write_str(".end")?;
    }
    for (k, (o, role)) in i.args.iter().zip(i.roles()).enumerate() {
        f.write_str(if k == 0 { " " } else { ", " })?;
        if let (Role::Target, Some(l)) = (role, label) {
            write!(f, "l{l}")?;
            continue;
        }
        write_operand(f, i.default_mask(), *role, o)?;
    }
    if let Some(s) = &i.second {
        write!(f, " + {}", s.op.name())?;
        for (k, (o, role)) in s.args.iter().zip(s.op.roles()).enumerate() {
            f.write_str(if k == 0 { " " } else { ", " })?;
            write_operand(f, s.op.default_mask(), *role, o)?;
        }
    }
    Ok(())
}

fn write_operand(f: &mut fmt::Formatter, default_mask: u8, role: Role, o: &Operand) -> fmt::Result {
    if o.inv {
        f.write_str("~")?;
    }
    match o.bank {
        Bank::Swizzle => return write!(f, "{}", Swizzle(o.num as u16)),
        Bank::Discard => return f.write_str("_"),
        // A branch's offset, signed (br), or address (ba).
        Bank::Imm if role == Role::Target => return write!(f, "#{}", o.num as i32),
        Bank::Imm => {
            if o.num < 0x100 {
                write!(f, "#{}", o.num)?;
            } else {
                write!(f, "#{:#x}", o.num)?;
            }
            return if o.format != Format::F32 {
                write!(f, ".{}", o.format.name())
            } else {
                Ok(())
            };
        }
        _ => {}
    }
    if o.neg {
        f.write_str("-")?;
    }
    if o.abs {
        f.write_str("|")?;
    }
    write!(f, "{}{}", o.bank.prefix(), o.num)?;
    if o.abs {
        f.write_str("|")?;
    }
    match role {
        Role::Dest if o.mask != default_mask => {
            f.write_str(".")?;
            for (k, c) in ['x', 'y', 'z', 'w'].iter().enumerate() {
                if o.mask >> k & 1 != 0 {
                    fmt::Write::write_char(f, *c)?;
                }
            }
            Ok(())
        }
        Role::VecSrc if o.swizzle != Swizzle::XYZW => write!(f, ".{}", o.swizzle),
        Role::Src if o.format != Format::F32 => {
            write!(f, ".{}", o.format.name())?;
            match o.half {
                Half::Whole => Ok(()),
                Half::Lo => f.write_str(".lo"),
                Half::Hi => f.write_str(".hi"),
            }
        }
        Role::CompSrc if o.comp != 0 => write!(f, ".{}", ['x', 'y', 'z', 'w'][o.comp as usize & 3]),
        _ if o.half == Half::Lo => f.write_str(".lo"),
        _ if o.half == Half::Hi => f.write_str(".hi"),
        _ => Ok(()),
    }
}
