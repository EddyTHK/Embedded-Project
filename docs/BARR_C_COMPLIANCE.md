# BARR-C:2018 compliance

- **Code:** this repository's `app_program/`. The work was done and measured in the
  team's earlier repository (`EddyTHK/Embedded-Systems-Project`) on branch
  `hopium2-barrc-cr1`, whose files are identical to this repository's.
  `f133c87` below is the commit before that work there (`hopium2-tests`).
- **Scope:** `app_program/` only (89 files, 17 132 lines). The professor's
  template (`kernel/`, `lib/`, `device/`, `include/`) is not the team's
  code and was not changed.
- **Checker:** `testing/barrc/barrc_check.py`. It parses every file with
  libclang using the firmware's own compile flags, and adds text checks.
- **Compiler:** `arm-none-eabi-gcc` with
  `-Wall -Wextra -Wconversion -Wsign-conversion -Wsign-compare`.

## 1. What changed, and proof that behaviour did not

The BARR-C work was done in two steps: the layout and naming fixes, then the
cast comments. Both change only how the code is written, never what it does.

**Proof: the firmware is byte-identical.** The normal firmware
(`NET=lwip MQTT=1`) built from this commit has the same `.uf2` as
`f133c87`:

| Build | sha256 (first 16 hex digits) |
|---|---|
| `f133c87`, normal | `a6d595a383464af3` |
| after the layout and naming fixes, normal | `a6d595a383464af3` (identical) |
| after the cast comments, compared with the code just before them, normal and `TEST=1` | `690d74d096d6a1d1` / `a73237f7e07bc254` (both identical) |

The `TEST=1` image differs only because `TEST_CHECK` prints `__LINE__` in
its failure messages, and reformatting moved line numbers. Every host test
passes before and after.

| Rule | Fix | Findings before → after |
|---|---|---|
| 1.2.a | Lines at most 80 characters (`.clang-format` at the repo root) | 1 144 → 0 |
| 1.3.a / 1.3.b | Braces on every body, each brace on its own line | 72 / 86 → 0 / 1 (*) |
| 1.6.a | A `/* Cast: ... */` comment on every cast, saying why the value fits the target type (the 254 run-time casts, each checked by reading where its value comes from) | 827 → 0 |
| 3.3.a | One statement per line | 19 → 0 |
| 3.3.c | `/*** end of file ***/` comment | 17 → 0 |
| 3.5.a / 3.6.a | No tabs, LF line endings | 42 / 2 → 0 |
| 4.2.a | Every `.c` has a header of the same name (`app_runtime.h`, `app_bench.h`, `mission_lifecycle.h`, `app_main.h`, `car_build_checks.h`, `motion_bench.h`, `subsystemN_test.h`) | 11 → 0 |
| 5.3.c | Signed/unsigned and narrowing conversions: explicit cast and mask at each site | 21 compiler warnings → 0 |
| 6.2.e | Prototype for every non-static function | 1 → 0 |
| 6.3.a | Function-like macros replaced by `static inline` functions (`car_crit_enter/exit`, IMU axis helpers, `hal_reg32` and the register helpers in `drv_gpio.c`, `CHECK`) | 24 → 6 |
| 7.1.e / f / j / k / m | Names: at least 3 characters, lowercase, `g_` globals, `p_` pointers, `b_` booleans | 432 / 6 / 5 / 64 / 126 → 0 |
| 8.1.a | One variable per declaration | 16 → 0 |
| 8.2.d | Every `else if` chain ends with `else` | 17 → 0 |
| 8.6.a | Constant on the left of `==` | 254 → 0 |

(*) The one remaining 1.3.b finding is the closing brace of a designated
initialiser (`subsystem5_test.c:58`), where clang-format keeps `}` on the
last field. It is cosmetic.

**How the cast comments were checked.**

- `testing/barrc/barrc_check.py` accepts a cast only if a `Cast:` comment
  belongs to the same statement: the comment must be on the cast's line or
  directly above that statement. A comment further up, belonging to another
  statement, does not count.
- Comparing token streams with comments and whitespace removed shows no
  code change in any of the 24 files.
- Each comment states the value range that makes the cast safe, for
  example "clamped to 30..150 first" or "3-bit field, all 8 values are
  mission states".
- Two comments depend on how the car is used, not only on the code:
  - `terrain.c`: the accelerometer sum of squares fits `int32_t` because
    calibration only runs with the car still, so the vector is about 1 g.
  - `mission_fsm.c`, fast bypass: `py_val > 0` while the car is alongside
    the box.

**Where `else {}` would have changed the code.** In
`line_task.c:process_code`, adding an empty final `else` changed GCC's
output by 4 bytes. The chain is written as `else { if (...) {...} }`
instead, which keeps the binary identical and still meets 8.2.d.

## 2. Remaining findings

The checker still reports these. Neither the compiler nor the uf2 can show
that a fix is safe, so they need a person to decide.

| Rule | Findings | Status | Proposed handling |
|---|---|---|---|
| 6.2.a | 28 functions over 100 lines. The worst are `mission_step` 745, `obs_profile` 446, `line_task` 326 and `fast_tick` 319. | **Open** | Split into `static` helpers, one subsystem at a time, re-running `test_car_logic` (5 027 checks) and a car run after each. The count rose from 18 to 28 because 80-column wrapping lengthened functions. No function gained logic. |
| 8.2.b | 43 `if` blocks nested deeper than two levels, 31 of them in `mission_fsm.c` | **Open** | Flatten with early-assigned flags or helper functions, done together with 6.2.a, because the deep nesting sits inside the long functions. |
| 1.7.d | 21 `continue` | Deviation (preferred practice) | Kept: each skips one invalid sample at the top of a loop. |
| 4.2.c | 14 `extern` variables in headers (`car_status.h`, `car_ipc.h`) | Deviation (preferred practice) | Kept: these are the CR1 shared status words, documented in `docs/CR1_DATA_REPRESENTATION.md`. |
| 5.2.c | 7 uses of `char` | False positive | These hold the decoded barcode letter `'A'`-`'Z'`, `'*'`, which is text. |
| 6.2.c | 72 functions with more than one `return` | Deviation (preferred practice) | Kept: these are guard clauses at function entry. |
| 6.3.a | 6 function-like macros: `CAR_MM`, `CAR_PIN_BIT`, `CAR_BITS_FOR`, `TEST_INIT`, `TEST_CHECK`, `TEST_SUMMARY` | Deviation | The first three are used in `_Static_assert`, array sizes and `#if`, where a function is not allowed. The `TEST_*` macros need `__FILE__`/`__LINE__` of the caller. |
| 1.1.a | Built as `-std=gnu11`, not C99 | Deviation | The build needs `_Static_assert` (C11), which the CR1 width checks use, and the template's GCC extensions. |
| 6.1.i / 6.5.b | The template's entry point `usermain`; the barcode timer callback `barcode_sample` (runs in interrupt context) is not named `*_isr` | Deviation / open | `usermain` is fixed by the template. Renaming `barcode_sample` is safe; it was left for the owner of subsystem 3. |

The checker cannot judge rules that need a reader: comment quality (2.x),
meaningful names, 1.4 precedence, and 3.1/3.2 spacing and alignment
(clang-format handles most of 3.1/3.2).

## 3. Reproduce

The full output for this code, with every finding by file and line, is
`testing/barrc/logs/2026-11-24_barrc_check.txt`.


```sh
pip install libclang clang-format
cd build_make && make NET=lwip MQTT=1 PICO_SDK_PATH=<sdk> -j8 > build.log && cd ..
python3 testing/barrc/barrc_check.py . build_make/build.log --details 400
make -C testing/host run
```

To repeat the byte-identical check, use the earlier repository: build `f133c87`
and the BARR-C commit of `hopium2-barrc-cr1`, and compare `sha256sum build_make/*.uf2`.

/*** end of file ***/
