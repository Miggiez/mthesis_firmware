#!/usr/bin/env python3
"""Patch main.rs: heartbeat via blocking lock + real error reporting."""
import re, sys, pathlib

p = pathlib.Path.home() / "sorting" / "src" / "main.rs"
src = p.read_text()
orig = src

# --- Fix 1: heartbeat uses blocking lock() but never holds it long.
#     try_lock() silently skipped heartbeats whenever a command held the lock,
#     which is exactly backwards: the heartbeat's job is to feed the watchdog.
old_hb = """    // 2. Background Heartbeat Thread: Feeds ESP32 link watchdog at 10 Hz
    let hb_link = Arc::clone(&link);
    thread::spawn(move || {
        loop {
            thread::sleep(Duration::from_millis(100));
            if let Ok(mut locked) = hb_link.try_lock() {
                let _ = locked.poll_status();
            }
        }
    });"""

new_hb = """    // 2. Background Heartbeat Thread: feeds the ESP32 link watchdog at 10 Hz.
    //    Uses lock() (blocking), NOT try_lock(): a skipped heartbeat means the
    //    ESP32's 1 s watchdog expires and forces the outputs OFF, so the
    //    heartbeat must not be starved by a command. Each poll is a single
    //    32-byte transfer (tens of microseconds), so the lock is held briefly.
    let hb_link = Arc::clone(&link);
    thread::spawn(move || {
        loop {
            thread::sleep(Duration::from_millis(100));
            match hb_link.lock() {
                Ok(mut locked) => {
                    if let Err(e) = locked.poll_status() {
                        eprintln!("[Heartbeat] poll failed: {}", e);
                    }
                }
                Err(e) => {
                    eprintln!("[Heartbeat] link mutex POISONED: {}", e);
                    return;
                }
            }
        }
    });"""

if old_hb not in src:
    print("ERROR: heartbeat block not found", file=sys.stderr)
    sys.exit(1)
src = src.replace(old_hb, new_hb)

# --- Fix 2: replace every silent `if let Ok(mut l) = link.lock()` command arm.
#     Previously a poisoned mutex made commands vanish with no output at all.
arms = [
    ("Message::ARMSOL", "l.transfer(CMD_ARM, 0).map(|_| ())"),

    ("Message::STRIKESOL", "l.strike()"),
    ("Message::CONVSLOW", "l.set_conveyor(CMD_CONV_SLOW)"),
    ("Message::CONVMED", "l.set_conveyor(CMD_CONV_MED)"),
    ("Message::CONVHIGH", "l.set_conveyor(CMD_CONV_HIGH)"),
    ("Message::CONVSTOP", "l.set_conveyor(CMD_CONV_STOP)"),
]

# ARMSOL is special: the file calls transfer() directly, so the expression we
# re-emit must be a Result<()> to match the other arms' error handling.
arm_call_override = {"Message::ARMSOL": "l.transfer(CMD_ARM, 0).map(|_| ())"}

for variant, call in arms:
    call = arm_call_override.get(variant, call)
    # Match the ORIGINAL body regardless of which call expression is present,
    # so this does not silently depend on the exact wording at the call site.
    old = re.compile(
        r"( *)Ok\(" + re.escape(variant) + r"\) => \{\n"
        r" *if let Ok\(mut l\) = link\.lock\(\) \{\n"
        r" *let _ = [^\n]*\n"
        r" *\}\n"
        r" *\}"
    )
    new = (
        f"            Ok({variant}) => {{\n"
        f"                match link.lock() {{\n"
        f"                    Ok(mut l) => {{\n"
        f"                        if let Err(e) = {call} {{\n"
        f"                            eprintln!(\"[SPI Error] {variant}: {{}}\", e);\n"
        f"                        }}\n"
        f"                    }}\n"
        f"                    Err(e) => eprintln!(\"[SPI FATAL] link mutex POISONED: {{}}\", e),\n"
        f"                }}\n"
        f"            }}"
    )
    src, n = old.subn(new, src)
    if n != 1:
        print(f"ERROR: arm {variant} matched {n} times (expected 1)", file=sys.stderr)
        sys.exit(1)

# --- Fix 3: RECORD must not unwrap() a possibly-poisoned mutex.
old_rec = """                let capture_result = tokio::task::spawn_blocking(move || {
                    let mut guard = l.lock().unwrap();
                    guard.read_vibration(Duration::from_secs(3))
                })
                .await;"""

new_rec = """                let capture_result = tokio::task::spawn_blocking(move || {
                    // Do NOT unwrap(): a poisoned mutex would panic here and
                    // take the whole command loop down with it.
                    match l.lock() {
                        Ok(mut guard) => guard.read_vibration(Duration::from_secs(3)),
                        Err(e) => Err(std::io::Error::new(
                            std::io::ErrorKind::Other,
                            format!("link mutex poisoned: {}", e),
                        )),
                    }
                })
                .await;"""

if old_rec not in src:
    print("ERROR: RECORD block not found", file=sys.stderr)
    sys.exit(1)
src = src.replace(old_rec, new_rec)

if src == orig:
    print("ERROR: nothing changed", file=sys.stderr)
    sys.exit(1)

p.write_text(src)
print("main.rs patched successfully")
print(f"  heartbeat: blocking lock + error reporting")
print(f"  {len(arms)} command arms: explicit error reporting")
print(f"  RECORD: no unwrap() on poisoned mutex")