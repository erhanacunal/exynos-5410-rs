//! The USSE assembler on the host, and its differential tester.
//!
//!     cargo run --release -- asm FILE [--rust NAME]
//!         assembles FILE: each instruction's words and text, or (--rust) a Rust constant
//!     cargo run --release -- dis FILE [--words]
//!         disassembles FILE: hexadecimal words (`0x` and `_` optional, separated by spaces
//!         or commas; `;` and `//` start comments), two an instruction; the listing assembles
//!         back to them. --words: each line ends with its words
//!     cargo run --release -- check FILE
//!         assembles FILE and has libusc assemble each of its instructions too: the words of
//!         each, and whether the two agree (a program's exact lines, not random ones)
//!     cargo run --release -- diff [--count N] [--seed S] [--op NAME] [--show K] [--vectors FILE]
//!         random instructions, each assembled by exynos_5410_usse and by libusc (the stock
//!         driver's assembler, `tools/libusc.py` under Unicorn), the words compared; also
//!         that each prints and parses back to itself, and that the words of each decode to
//!         an instruction that encodes to them again and prints so. --vectors writes the agreed ones as
//!         `text ; words` lines (the crate's test corpus).
//!
//! The oracle needs Python with `unicorn` and `pyelftools`, and the blob (`$LIBUSC`, by
//! default E:/repo/galaxy_s4/vendor/lib/libusc.so). Python is `$PYTHON` or `python`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, ExitCode, Stdio};

use exynos_5410_usse::{
    assemble, decode, disassemble, encode, parse, useasm, Bank, Chan, Cond, Format, Half, Inst, Mods, Op, Operand, Pred, Role,
    Second, Swizzle, Test,
};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let r = match args.first().map(String::as_str) {
        Some("asm") => cmd_asm(&args[1..]),
        Some("check") => cmd_check(&args[1..]),
        Some("dis") => cmd_dis(&args[1..]),
        Some("diff") => cmd_diff(&args[1..]),
        _ => Err(USAGE.into()),
    };
    match r {
        Ok(code) => code,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::from(2)
        }
    }
}

const USAGE: &str = "usage: usse asm FILE [--rust NAME]\n       usse diff [--count N] [--seed S] [--op NAME] [--show K] [--vectors FILE]";

fn opt<'a>(args: &'a [String], name: &str) -> Option<&'a str> {
    args.iter().position(|a| a == name).and_then(|k| args.get(k + 1)).map(String::as_str)
}

fn cmd_asm(args: &[String]) -> Result<ExitCode, String> {
    let path = args.first().ok_or(USAGE)?;
    let src = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut words = vec![0u32; 2 * src.lines().count()];
    let n = assemble(&src, &mut words).map_err(|e| format!("{path}:{e}"))?;
    let texts: Vec<String> = src.lines().filter_map(|l| parse(l).ok().flatten()).map(|i| i.to_string()).collect();
    if let Some(name) = opt(args, "--rust") {
        println!("pub const {name}: [u32; {n}] = [");
        for (k, t) in texts.iter().enumerate() {
            println!("    {:#010x}, {:#010x}, // {t}", words[2 * k], words[2 * k + 1]);
        }
        println!("];");
    } else {
        for (k, t) in texts.iter().enumerate() {
            println!("{:08x} {:08x}  {t}", words[2 * k], words[2 * k + 1]);
        }
    }
    Ok(ExitCode::SUCCESS)
}

fn cmd_dis(args: &[String]) -> Result<ExitCode, String> {
    let path = args.first().ok_or(USAGE)?;
    let src = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut words = Vec::new();
    for (k, line) in src.lines().enumerate() {
        let line = line.split(';').next().unwrap_or("");
        let line = line.split("//").next().unwrap_or("");
        for tok in line.split([' ', '\t', ',']).filter(|t| !t.is_empty()) {
            let hex = tok.trim_start_matches("0x").trim_start_matches("0X").replace('_', "");
            let w = u32::from_str_radix(&hex, 16).map_err(|_| format!("{path}:{}: not a word: {tok}", k + 1))?;
            words.push(w);
        }
    }
    if words.len() % 2 != 0 {
        return Err(format!("{path}: an odd number of words"));
    }
    let mut out = String::new();
    let unknown = disassemble(&words, args.iter().any(|a| a == "--words"), &mut out).map_err(|_| "a line too long")?;
    print!("{out}");
    if unknown > 0 {
        eprintln!("{unknown} of {} not decoded", words.len() / 2);
    }
    Ok(ExitCode::SUCCESS)
}

fn cmd_check(args: &[String]) -> Result<ExitCode, String> {
    let path = args.first().ok_or(USAGE)?;
    let src = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut insts = Vec::new();
    for (k, line) in src.lines().enumerate() {
        if let Some(i) = parse(line).map_err(|e| format!("{path}:{}: {e}", k + 1))? {
            insts.push(i);
        }
    }
    let lowered: Vec<useasm::UseInst> = insts.iter().map(useasm::lower).collect();
    let theirs = Oracle::start()?.assemble(&lowered)?;
    let mut bad = 0;
    for (i, t) in insts.iter().zip(theirs) {
        let ours = encode(i).map_err(|e| format!("{i}: {e}"))?;
        let verdict = match t {
            Ok(w) if w[..] == ours[..] => "same".to_string(),
            Ok(w) => format!("DIFFER: libusc {:08x} {:08x}", w[0], w[1]),
            Err(why) => format!("libusc rejects it: {why}"),
        };
        if verdict != "same" {
            bad += 1;
        }
        println!("{:08x} {:08x}  {:<48} {verdict}", ours[0], ours[1], i.to_string());
    }
    Ok(if bad == 0 { ExitCode::SUCCESS } else { ExitCode::FAILURE })
}

/// A small, seeded random source (xorshift64*).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }
    fn pick<T: Copy>(&mut self, xs: &[T]) -> T {
        xs[self.below(xs.len() as u64) as usize]
    }
}

/// A register number: mostly small and even (what the vector instructions want), sometimes
/// anything up to past the fields' range, to check that both sides reject the same.
fn number(r: &mut Rng) -> u32 {
    match r.below(10) {
        0..=6 => 2 * r.below(16) as u32,
        7..=8 => r.below(128) as u32,
        _ => r.below(400) as u32,
    }
}

fn bank(r: &mut Rng, extra: bool) -> Bank {
    let common = [Bank::Temp, Bank::Temp, Bank::Primary, Bank::Output, Bank::Secondary];
    if extra && r.chance(10) { r.pick(&[Bank::Const, Bank::Imm]) } else { r.pick(&common) }
}

/// The swizzles worth trying: the identity and the replicates often, else any.
fn swizzle(r: &mut Rng) -> Swizzle {
    match r.below(4) {
        0 => Swizzle::XYZW,
        1 => r.pick(&[Swizzle::XXXX, Swizzle::YYYY, Swizzle::ZZZZ, Swizzle::WWWW]),
        _ => Swizzle(r.below(4096) as u16),
    }
}

/// The instructions that take a test.
fn testable(op: Op) -> bool {
    matches!(op, Op::Vmul | Op::Vadd | Op::Vfrc | Op::Vdsx | Op::Vdsy | Op::Vmin | Op::Vmax | Op::Vdp)
}

/// A random operand of a dual-issue pair: mostly an internal register (i0..i2, now and then
/// i3), else a register of the usual banks.
fn pair_operand(r: &mut Rng, role: Role, internal: bool) -> Operand {
    let mut o = if internal {
        Operand::new(Bank::Internal, if r.chance(95) { r.below(3) as u32 } else { 3 })
    } else {
        Operand::new(bank(r, role != Role::Dest), number(r))
    };
    if o.bank == Bank::Imm {
        return Operand::imm(r.below(8) as u32);
    }
    match role {
        Role::Dest => {
            o.mask = if r.chance(75) { 0 } else { 1 + r.below(15) as u8 };
            if o.bank == Bank::Secondary && r.chance(80) {
                o.bank = Bank::Temp;
            }
        }
        Role::VecSrc => {
            o.swizzle = swizzle(r);
            o.neg = r.chance(20);
            o.abs = r.chance(15);
        }
        _ => {
            o.comp = if r.chance(60) { 0 } else { r.below(4) as u8 };
            o.neg = r.chance(20);
            o.abs = r.chance(15);
        }
    }
    o
}

/// A random dual-issue pair with `op` first: mostly the shapes libusc's tables allow, with
/// one of the sources from the unified store.
fn random_pair(r: &mut Rng, op: Op) -> Inst {
    let seconds: Vec<Op> = Op::ALL.iter().copied().filter(|o| o.dual().is_some_and(|d| d.second.is_some())).collect();
    let second = r.pick(&seconds);
    let mut i = Inst::new(op, &[]);
    let first_internal = r.chance(50);
    let ra = op.roles();
    let rb = second.roles();
    let us_src = r.below((ra.len() + rb.len() - 2) as u64) as usize;
    let mut k = 0;
    for (n, role) in ra.iter().enumerate() {
        let internal = if n == 0 { first_internal ^ r.chance(3) } else { (k == us_src) == r.chance(5) };
        if n > 0 {
            k += 1;
        }
        i.args[n] = pair_operand(r, *role, internal);
    }
    let mut args = [Operand::imm(0); 4];
    for (n, role) in rb.iter().enumerate() {
        let internal = if n == 0 { !first_internal ^ r.chance(3) } else { (k == us_src) == r.chance(5) };
        if n > 0 {
            k += 1;
        }
        args[n] = pair_operand(r, *role, internal);
    }
    i.second = Some(Second { op: second, args });
    if r.chance(40) {
        i.pred = r.pick(&Pred::ALL);
    }
    for (m, p) in [(Mods::SKIPINV, 40), (Mods::NOSCHED, 10), (Mods::F16, 20), (Mods::END, 3), (Mods::F2, 3)] {
        if r.chance(p) {
            i.mods = i.mods.with(m);
        }
    }
    if r.chance(3) {
        i.repeat = 1 + r.below(3) as u8;
    }
    i
}

fn random_inst(r: &mut Rng, op: Op) -> Inst {
    if op.dual().is_some() {
        return random_pair(r, op);
    }
    let mut i = Inst::new(op, &[]);
    // A move on a test always has one.
    if matches!(op, Op::Vmovc | Op::Vmovcu8) && r.chance(97) {
        i.test = Some(Test { cond: r.pick(&Cond::ALL), chan: if r.chance(90) { Chan::C0 } else { r.pick(&Chan::ALL) } });
    } else if testable(op) && r.chance(40) {
        i.test = Some(Test { cond: r.pick(&Cond::ALL), chan: if r.chance(60) { Chan::C0 } else { r.pick(&Chan::ALL) } });
    }
    let roles = i.roles();
    let mut args = [Operand::imm(0); exynos_5410_usse::MAX_ARGS];
    for (k, role) in roles.iter().enumerate() {
        let mut o = Operand::new(Bank::Temp, number(r));
        match role {
            Role::PredDest => o = Operand::p(if r.chance(90) { r.below(4) as u32 } else { 4 }),
            Role::Dest if i.test.is_some() && !matches!(op, Op::Vmovc | Op::Vmovcu8) && r.chance(25) => o = Operand::discard().mask(1),
            Role::Dest => {
                o.bank = bank(r, false);
                let def = i.default_mask();
                o.mask = if r.chance(70) {
                    def
                } else if def == 0 {
                    r.below(2) as u8
                } else {
                    1 + r.below(15) as u8
                };
            }
            Role::Src | Role::VecSrc | Role::CompSrc | Role::HalfSrc => {
                o.bank = bank(r, true);
                o.neg = r.chance(15);
                o.abs = r.chance(15);
                o.inv = r.chance(if op.bitwise() { 20 } else { 2 });
                if *role == Role::VecSrc {
                    o.swizzle = swizzle(r);
                    if i.test.is_some() && r.chance(50) {
                        o.swizzle = Swizzle::XYZW;
                    }
                }
                if *role == Role::CompSrc {
                    o.comp = r.below(4) as u8;
                }
                if *role == Role::HalfSrc {
                    o.half = r.pick(&[Half::Whole, Half::Lo, Half::Hi, Half::Lo, Half::Hi]);
                }
                if op == Op::Imae {
                    o.neg = r.chance(3);
                    o.abs = r.chance(3);
                }
                if *role == Role::Src && r.chance(if k == 1 && is_smp(op) { 30 } else { 3 }) {
                    o.format = r.pick(&[Format::F16, Format::C10]);
                }
                // ima16's b and c: a byte (of a register, .lo or .hi; mostly).
                if op == Op::Ima16 && matches!(k, 2 | 3) && r.chance(50) {
                    o.format = r.pick(&[Format::U8, Format::S8, Format::O8]);
                    o.half = if r.chance(90) { r.pick(&[Half::Lo, Half::Hi]) } else { Half::Whole };
                } else if op == Op::Ima16 && r.chance(3) {
                    o.half = r.pick(&[Half::Lo, Half::Hi]);
                }
                if o.bank == Bank::Imm {
                    let inv = o.inv;
                    let format = o.format;
                    o = Operand::imm(if op.bitwise() && k == 2 {
                        // 16 bits, rotated; complemented; or anything.
                        let v = r.below(1 << 16) as u32;
                        match r.below(4) {
                            0 => v,
                            1 => v.rotate_left(r.below(32) as u32),
                            2 => !v.rotate_left(r.below(32) as u32),
                            _ => r.next() as u32,
                        }
                    } else if matches!(op, Op::Ima16 | Op::Imae) || op.int16() {
                        // Signed 7 bits, or 0..127: both edges.
                        (r.below(220) as i32 - 80) as u32
                    } else {
                        r.below(140) as u32
                    });
                    o.inv = inv;
                    if Format::BYTES.contains(&format) {
                        o.format = format;
                    }
                }
            }
            Role::Imm => {
                o = Operand::imm(match op {
                    Op::Limm => r.next() as u32,
                    // The next phase's address (20 bits), its temporaries (by fours, to 1020).
                    Op::Phasimm if k == 0 => match r.below(3) {
                        0 => 0,
                        1 => r.below(64) as u32,
                        _ => r.below(1 << 21) as u32,
                    },
                    Op::Phasimm if r.chance(90) => 4 * r.below(260) as u32,
                    Op::Phasimm => r.below(1100) as u32,
                    _ if r.chance(90) => r.below(4) as u32,
                    _ => r.below(200) as u32,
                });
            }
            Role::Target => {
                // Near targets mostly, either way; sometimes the field's edges and past them.
                let edge = 1u32 << 19;
                o = Operand::imm(match r.below(10) {
                    0..=5 => (r.below(64) as i32 - 32) as u32,
                    6..=7 => r.below(1 << 20) as u32,
                    _ => r.pick(&[edge - 1, edge, edge.wrapping_neg(), edge.wrapping_neg() - 1, 2 * edge - 1, 2 * edge, u32::MAX]),
                });
            }
            Role::Drc => o = Operand::new(Bank::Drc, if r.chance(90) { r.below(2) as u32 } else { 2 }),
            Role::Swizzle => {
                let lanes = if r.chance(85) { 4 } else { 8 };
                let s = [0, 1, 2, 3].map(|_| r.below(lanes) as u8);
                o = Operand::new(Bank::Swizzle, Swizzle::new(s).0 as u32);
            }
        }
        args[k] = o;
    }
    i.args = args;
    if r.chance(40) {
        i.pred = r.pick(&Pred::ALL);
    }
    for (m, _) in Mods::NAMES {
        let p = match m {
            Mods::SKIPINV => 50,
            Mods::F2 => 15,
            Mods::NOSCHED | Mods::END => 10,
            Mods::SCALE if matches!(op, Op::Vpck(..)) => 50,
            Mods::F32 | Mods::F16 | Mods::DATA | Mods::INFO | Mods::MINPACK if is_smp(op) => 20,
            Mods::FREEP if matches!(op, Op::Emitstate | Op::Emitvertex) => 30,
            Mods::ALLINST | Mods::ANYINST if matches!(op, Op::Br | Op::Ba) => 20,
            Mods::SIGNED if matches!(op, Op::Ima16 | Op::Imae) => 40,
            Mods::S16 | Mods::U32 if op == Op::Imae => 35,
            Mods::CIN | Mods::COUT | Mods::I1 if op == Op::Imae => 30,
            Mods::SAMPLE | Mods::SELECTIVE | Mods::PERINST if op == Op::Phasimm => 30,
            Mods::U8 | Mods::I16 | Mods::I32 | Mods::C10 | Mods::F16 | Mods::F32
                if matches!(op, Op::Vmov | Op::Vmovc | Op::Vmovcu8) =>
            {
                18
            }
            Mods::WAITPT | Mods::WAITVCULL | Mods::WAITEND if op == Op::Phasimm => 25,
            // The others have no meaning on this instruction, for either assembler.
            _ => 0,
        };
        if r.chance(p) {
            i.mods = i.mods.with(m);
        }
    }
    // Up to 16: libusc takes more and silently wraps the 4-bit count (17 is 1).
    if r.chance(25) {
        i.repeat = 1 + r.below(16) as u8;
    }
    i
}

fn is_smp(op: Op) -> bool {
    op.sample().is_some()
}

/// `tools/libusc.py --serve`, a request a line.
struct Oracle {
    _child: Child,
    to: ChildStdin,
    from: BufReader<ChildStdout>,
}

impl Oracle {
    fn start() -> Result<Oracle, String> {
        let script = concat!(env!("CARGO_MANIFEST_DIR"), "/../libusc.py");
        let python = std::env::var("PYTHON").unwrap_or_else(|_| "python".into());
        let mut child = Command::new(&python)
            .args(["-I", script, "--serve"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(|e| format!("{python} {script}: {e}"))?;
        let to = child.stdin.take().unwrap();
        let from = BufReader::new(child.stdout.take().unwrap());
        Ok(Oracle { _child: child, to, from })
    }

    /// The replies to a batch: the words, or the rejection.
    fn assemble(&mut self, batch: &[useasm::UseInst]) -> Result<Vec<Result<Vec<u32>, String>>, String> {
        let mut req = String::new();
        for u in batch {
            write!(req, "{:x} {:x} {:x} {:x} {:x} {:x}", u.op, u.flags1, u.flags2, u.flags3, u.test, u.nargs).unwrap();
            for a in &u.args[..u.nargs] {
                write!(req, " {:x} {:x} {:x} {:x}", a[0], a[1], a[2], a[3]).unwrap();
            }
            // A pair: the second operation after a bar.
            if let Some(s) = &u.second {
                write!(req, " | {:x} {:x} 0 0 0 {:x}", s.op, s.flags1, s.nargs).unwrap();
                for a in &s.args[..s.nargs] {
                    write!(req, " {:x} {:x} {:x} {:x}", a[0], a[1], a[2], a[3]).unwrap();
                }
            }
            // A branch: label 0 at its target. A br placed at 2^19 so that no target is
            // below 0 (nor 0xffffffff, which libusc takes for a label not yet known).
            if let Some(l) = u.label {
                let at = if u.op == Op::Br.useasm() { 1u32 << 19 } else { 0 };
                write!(req, " 0 {at:x} {:x}", l.wrapping_add(at)).unwrap();
            }
            req.push('\n');
        }
        self.to.write_all(req.as_bytes()).and_then(|_| self.to.flush()).map_err(|e| format!("oracle: {e}"))?;
        let mut out = Vec::with_capacity(batch.len());
        for _ in batch {
            let mut line = String::new();
            if self.from.read_line(&mut line).map_err(|e| format!("oracle: {e}"))? == 0 {
                return Err("oracle: exited (is unicorn installed, the blob there?)".into());
            }
            let line = line.trim_end();
            out.push(if let Some(rest) = line.strip_prefix("ok ") {
                let mut f = rest.split(' ').skip(1);
                Ok(f.by_ref().map(|w| u32::from_str_radix(w, 16).unwrap()).collect())
            } else {
                Err(line.strip_prefix("err ").unwrap_or(line).to_string())
            });
        }
        Ok(out)
    }
}

#[derive(Default)]
struct Tally {
    same: u32,
    differ: u32,
    too_lax: u32,
    gap: u32,
    both_reject: u32,
    text: u32,
    dis: u32,
}

fn cmd_diff(args: &[String]) -> Result<ExitCode, String> {
    let count: u32 = opt(args, "--count").map_or(Ok(5000), str::parse).map_err(|_| "bad --count")?;
    let seed: u64 = opt(args, "--seed").map_or(Ok(1), str::parse).map_err(|_| "bad --seed")?;
    let show: u32 = opt(args, "--show").map_or(Ok(3), str::parse).map_err(|_| "bad --show")?;
    let ops: Vec<Op> = match opt(args, "--op") {
        Some(names) => names
            .split(',')
            .map(|n| Op::from_name(n).ok_or(format!("unknown instruction {n}")))
            .collect::<Result<_, _>>()?,
        None => Op::ALL.to_vec(),
    };
    let mut vectors = opt(args, "--vectors").map(|_| String::new());
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let mut oracle = Oracle::start()?;
    let mut tally: BTreeMap<String, Tally> = BTreeMap::new();
    let mut shown: BTreeMap<(String, &'static str), u32> = BTreeMap::new();
    // A test form counts apart from the plain one.
    let key = |i: &Inst| if i.test.is_some() { format!("{}.t", i.op.name()) } else { i.op.name().to_string() };
    let mut report = |k: &str, kind: &'static str, msg: String| {
        let n = shown.entry((k.to_string(), kind)).or_insert(0);
        *n += 1;
        if *n <= show {
            println!("{k:<10} {kind:<11} {msg}");
        }
    };
    let hex = |w: &[u32]| w.iter().map(|x| format!("{x:08x}")).collect::<Vec<_>>().join(" ");

    let mut done = 0;
    while done < count {
        let n = (count - done).min(256);
        let insts: Vec<Inst> = (0..n)
            .map(|k| {
                let op = ops[(done + k) as usize % ops.len()];
                // Two in three from what ours accepts (does libusc agree, word for word?),
                // the rest from anywhere (what does libusc take that ours does not?).
                let mut i = random_inst(&mut rng, op);
                if k % 3 != 0 {
                    for _ in 0..500 {
                        if encode(&i).is_ok() {
                            break;
                        }
                        i = random_inst(&mut rng, op);
                    }
                }
                i
            })
            .collect();
        let lowered: Vec<useasm::UseInst> = insts.iter().map(useasm::lower).collect();
        let theirs = oracle.assemble(&lowered)?;
        for (i, t) in insts.iter().zip(theirs) {
            let k = key(i);
            let e = tally.entry(k.clone()).or_default();
            let text = i.to_string();
            match parse(&text) {
                Ok(Some(back)) if back == *i => {}
                other => {
                    e.text += 1;
                    report(&k, "TEXT", format!("{text}  parses to {other:?}"));
                }
            }
            // The disassembler: ours' words (or libusc's, where only it accepts) decode to an
            // instruction that encodes to them again and prints so.
            let words = encode(i).ok().or(t.as_ref().ok().and_then(|w| w[..].try_into().ok()));
            if let Some(w) = words {
                match decode(w) {
                    Ok(j) if encode(&j) == Ok(w) && parse(&j.to_string()) == Ok(Some(j)) => {}
                    Err(_) if encode(i).is_err() => {} // libusc's alone: a gap, not decoded either
                    other => {
                        e.dis += 1;
                        report(&k, "DIS", format!("{text}  {}  decodes to {other:?}", hex(&w)));
                    }
                }
            }
            match (encode(i), t) {
                (Ok(ours), Ok(theirs)) if ours[..] == theirs[..] => {
                    e.same += 1;
                    if let Some(v) = vectors.as_mut() {
                        writeln!(v, "{text:<56} ; {}", hex(&ours)).unwrap();
                    }
                }
                (Ok(ours), Ok(theirs)) => {
                    e.differ += 1;
                    let x: Vec<u32> = ours.iter().zip(&theirs).map(|(a, b)| a ^ b).collect();
                    report(&k, "DIFFER", format!("{text}\n{:22}ours {}  libusc {}  xor {}", "", hex(&ours), hex(&theirs), hex(&x)));
                }
                (Ok(ours), Err(why)) => {
                    e.too_lax += 1;
                    report(&k, "TOO-LAX", format!("{text}\n{:22}ours {}  libusc: {why}", "", hex(&ours)));
                }
                (Err(why), Ok(theirs)) => {
                    e.gap += 1;
                    report(&k, "gap", format!("{text}\n{:22}libusc {}  ours: {why}", "", hex(&theirs)));
                }
                (Err(_), Err(_)) => e.both_reject += 1,
            }
        }
        done += n;
    }

    println!("\n{:<11} {:>6} {:>6} {:>7} {:>6} {:>6} {:>5} {:>5}", "", "same", "DIFFER", "TOO-LAX", "gap", "both-x", "TEXT", "DIS");
    let mut bad = 0;
    for (name, t) in &tally {
        println!("{name:<11} {:>6} {:>6} {:>7} {:>6} {:>6} {:>5} {:>5}", t.same, t.differ, t.too_lax, t.gap, t.both_reject, t.text, t.dis);
        bad += t.differ + t.too_lax + t.text + t.dis;
    }
    println!("\nDIFFER: both accept, the words differ. TOO-LAX: ours accepts what libusc rejects.");
    println!("gap: libusc accepts what ours rejects (not covered yet). both-x: both reject.");
    println!("DIS: words that do not decode to an instruction that encodes to them and prints so.");
    if let (Some(path), Some(v)) = (opt(args, "--vectors"), vectors) {
        std::fs::write(path, v).map_err(|e| format!("{path}: {e}"))?;
    }
    Ok(if bad == 0 { ExitCode::SUCCESS } else { ExitCode::FAILURE })
}
