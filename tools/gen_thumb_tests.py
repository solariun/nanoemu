#!/usr/bin/env python3
# arduinoEmu - regenerates tests/thumb_cases.h: small Thumb / Thumb-2 programs assembled with arm-none-eabi-as
# (Arduino's toolchain), each with its starting registers and the registers, flags and memory it must leave.
# The test (tests/test_thumb.cpp) needs no assembler: the machine code is in the generated header.
#   python3 tools/gen_thumb_tests.py [path/to/arm-none-eabi-]
import glob
import os
import subprocess
import sys
import tempfile

# Image layout: the vector table at 0, the case's code at 0x100, fixed handlers after it.
CODE, HARDFAULT, SVCALL, SYSTICK = 0x100, 0x400, 0x420, 0x440
STACK_TOP = 0x20001000

# (name, cpu, code, svc handler code, start registers, expected {"r0": v, "flags": "NZCVQ"...,
#  "mem": {addr: word}, "ipsr": n})
CASES = [
    ("adds sets N and V on signed overflow", "cortex-m3", "adds r0, r1, r2", "", {"r1": 0x7FFFFFFF, "r2": 1},
     {"r0": 0x80000000, "flags": "NV"}),
    ("subs sets Z and C when equal", "cortex-m3", "subs r0, r1, r2", "", {"r1": 5, "r2": 5}, {"r0": 0, "flags": "ZC"}),
    ("lsls by 4 shifts the last bit out into C", "cortex-m3", "lsls r0, r1, #4", "", {"r1": 0xF0000001},
     {"r0": 0x10, "flags": "C"}),
    ("muls", "cortex-m0plus", "muls r0, r1, r0", "", {"r0": 6, "r1": 7}, {"r0": 42}),
    ("str / ldr / ldrb / ldrsh", "cortex-m3",
     "ldr r3, =0x20000100\n str r1, [r3, #4]\n ldr r0, [r3, #4]\n ldrb r2, [r3, #5]\n ldrsh r4, [r3, #6]", "",
     {"r1": 0x8001A55A}, {"r0": 0x8001A55A, "r2": 0xA5, "r4": 0xFFFF8001, "mem": {0x20000104: 0x8001A55A}}),
    ("push / pop keep the stack balanced", "cortex-m0plus",
     "mov r6, sp\n push {r4, lr}\n movs r4, #9\n pop {r4, r5}\n mov r7, sp", "", {"r4": 3, "r14": 0x1234},
     {"r4": 3, "r5": 0x1234, "r6": STACK_TOP, "r7": STACK_TOP}),
    ("a counted loop with bne", "cortex-m0plus",
     "movs r0, #0\n movs r1, #10\n1: adds r0, r0, r1\n subs r1, #1\n bne 1b", "", {}, {"r0": 55, "r1": 0, "flags": "ZC"}),
    ("bl and bx lr", "cortex-m0plus", "bl 1f\n b 2f\n1: movs r0, #7\n bx lr\n2: nop", "", {}, {"r0": 7}),
    ("cbz skips", "cortex-m3", "movs r0, #0\n cbz r0, 1f\n movs r1, #1\n1: movs r2, #2", "", {"r1": 0},
     {"r1": 0, "r2": 2}),
    ("an ite block", "cortex-m3", "cmp r0, r1\n ite gt\n movgt r2, #1\n movle r2, #2", "", {"r0": 3, "r1": 5},
     {"r2": 2, "flags": "N"}),
    ("16-bit adds inside an IT block leave the flags", "cortex-m3", "cmp r0, r0\n it eq\n addeq r1, r1, r2", "",
     {"r0": 1, "r1": 0xFFFFFFFF, "r2": 1}, {"r1": 0, "flags": "ZC"}),
    ("udiv / sdiv / divide by zero gives 0", "cortex-m3", "udiv r0, r1, r2\n sdiv r3, r4, r2\n udiv r5, r1, r6", "",
     {"r1": 100, "r2": 7, "r4": 0xFFFFFF9C, "r6": 0}, {"r0": 14, "r3": 0xFFFFFFF2, "r5": 0}),
    ("ubfx / sbfx / bfi / bfc", "cortex-m3",
     "ubfx r0, r1, #4, #8\n sbfx r2, r1, #28, #4\n bfi r3, r1, #8, #4\n bfc r4, #0, #16", "",
     {"r1": 0x92345678, "r3": 0, "r4": 0xFFFFFFFF}, {"r0": 0x67, "r2": 0xFFFFFFF9, "r3": 0x800, "r4": 0xFFFF0000}),
    ("clz / rbit / rev / rev16 / revsh", "cortex-m3",
     "clz r0, r1\n rbit r2, r1\n rev r3, r5\n rev16 r4, r5\n revsh r6, r5", "",
     {"r1": 0x00010000, "r5": 0x11223380}, {"r0": 15, "r2": 0x00008000, "r3": 0x80332211, "r4": 0x22118033,
                                             "r6": 0xFFFF8033}),
    ("umull / smull / mla / mls", "cortex-m3",
     "umull r0, r1, r2, r3\n smull r4, r5, r6, r3\n mla r7, r3, r3, r2\n mls r8, r3, r3, r2", "",
     {"r2": 0xFFFFFFFF, "r3": 2, "r6": 0xFFFFFFFF},
     {"r0": 0xFFFFFFFE, "r1": 1, "r4": 0xFFFFFFFE, "r5": 0xFFFFFFFF, "r7": 3, "r8": 0xFFFFFFFB}),
    ("ssat / usat saturate and set Q", "cortex-m3", "ssat r0, #8, r1\n usat r2, #8, r3", "",
     {"r1": 300, "r3": 0xFFFFFFFB}, {"r0": 127, "r2": 0, "flags": "Q"}),
    ("strd / ldrd / stmia / ldmdb", "cortex-m3",
     "ldr r4, =0x20000200\n strd r0, r1, [r4]\n ldrd r2, r3, [r4]\n add r5, r4, #16\n stmia r5!, {r0, r1}\n"
     " ldmdb r5, {r6, r7}", "",
     {"r0": 0xCAFE, "r1": 0xBEEF}, {"r2": 0xCAFE, "r3": 0xBEEF, "r5": 0x20000218, "r6": 0xCAFE, "r7": 0xBEEF,
                                    "mem": {0x20000210: 0xCAFE, 0x20000214: 0xBEEF}}),
    ("tbb jumps through a byte table", "cortex-m3",
     "tbb [pc, r0]\n1: .byte (2f-1b)/2, (3f-1b)/2\n .align 1\n2: movs r1, #1\n b 4f\n3: movs r1, #2\n4: nop", "",
     {"r0": 1}, {"r1": 2}),
    ("ldrex / strex: the second strex fails", "cortex-m3",
     "ldr r4, =0x20000300\n ldrex r0, [r4]\n adds r0, #1\n strex r1, r0, [r4]\n strex r2, r0, [r4]\n ldr r3, [r4]",
     "", {}, {"r1": 0, "r2": 1, "r3": 1}),
    ("svc: the handler runs, the frame comes back", "cortex-m0plus",
     "movs r1, #0x11\n mov r6, sp\n svc #3\n mov r7, sp", "ldr r2, =0x20000400\n movs r1, #0x5A\n str r1, [r2]\n bx lr",
     {}, {"r1": 0x11, "r6": STACK_TOP, "r7": STACK_TOP, "ipsr": 0, "mem": {0x20000400: 0x5A}}),
    ("cpsid / mrs primask / cpsie", "cortex-m0plus", "cpsid i\n mrs r0, primask\n cpsie i\n mrs r1, primask", "",
     {}, {"r0": 1, "r1": 0}),
    ("Cortex-M0+: a Thumb-2 divide stops the core as a HardFault", "cortex-m0plus", ".inst.w 0xFBB1F0F2", "", {},
     {"fault": "HardFault: undefined instruction at 0x00000100"}),
    # the stacked xPSR is guest memory: a forged exception number must stop the core, never index the NVIC tables
    ("exception return to a forged exception number stops the core", "cortex-m0plus", "svc #1",
     "ldr r1, [sp, #28]\n movs r2, #200\n orrs r1, r2\n str r1, [sp, #28]\n ldr r0, =0xFFFFFFF1\n bx r0", {},
     {"fault": "HardFault: exception return to invalid exception number 200"}),
    ("adc / sbc / rsb with carry", "cortex-m3", "adds r0, r1, r1\n adcs r2, r3, r3\n sbcs r4, r5, r6\n rsb r7, r6, #0",
     "", {"r1": 0x80000000, "r3": 1, "r5": 10, "r6": 3}, {"r0": 0, "r2": 3, "r4": 6, "r7": 0xFFFFFFFD, "flags": "C"}),
    ("ror / asr / lsr by register", "cortex-m3", "rors r0, r1\n asrs r2, r1\n lsrs r3, r1", "",
     {"r0": 0x000000F1, "r1": 4, "r2": 0x80000000, "r3": 0x80000000},
     {"r0": 0x1000000F, "r2": 0xF8000000, "r3": 0x08000000}),
]

DISASM = [  # (cpu, asm, the disassembler's text)
    ("cortex-m3", "adds r0, r1, r2", "adds r0, r1, r2"),
    ("cortex-m3", "ldr r0, [r3, #4]", "ldr r0, [r3, #4]"),
    ("cortex-m3", "push {r4, r5, r6, lr}", "push {r4, r5, r6, lr}"),
    ("cortex-m3", "udiv r0, r1, r2", "udiv r0, r1, r2"),
    ("cortex-m3", "ubfx r0, r1, #4, #8", "ubfx r0, r1, #4, #8"),
    ("cortex-m3", "movw r0, #0x1234", "movw r0, #4660"),
    ("cortex-m3", "bx lr", "bx lr"),
    ("cortex-m3", "cpsid i", "cpsid i"),
]


def tools(prefix):
    if prefix:
        return prefix
    c = sorted(glob.glob(os.path.expanduser("~/Library/Arduino15/packages/arduino/tools/arm-none-eabi-gcc/*/bin/")) +
               glob.glob(os.path.expanduser("~/.arduino15/packages/arduino/tools/arm-none-eabi-gcc/*/bin/")))
    if not c:
        sys.exit("arm-none-eabi-as not found: pass its prefix")
    return c[-1] + "arm-none-eabi-"


def assemble(pre, cpu, src):
    with tempfile.TemporaryDirectory() as d:
        s, o, b = os.path.join(d, "t.s"), os.path.join(d, "t.o"), os.path.join(d, "t.bin")
        open(s, "w").write(src)
        subprocess.check_call([pre + "as", "-mcpu=" + cpu, "-mthumb", "-o", o, s])
        subprocess.check_call([pre + "objcopy", "-O", "binary", "-j", ".text", o, b])
        return open(b, "rb").read()


def image(pre, cpu, code, svc):
    vec = [STACK_TOP, CODE | 1, HARDFAULT | 1, HARDFAULT | 1, HARDFAULT | 1, HARDFAULT | 1, HARDFAULT | 1, 0, 0, 0, 0,
           SVCALL | 1, 0, 0, HARDFAULT | 1, SYSTICK | 1]
    src = ".syntax unified\n.thumb\n.text\n" + "".join(".word 0x%08X\n" % w for w in vec)
    src += ".org 0x%X\n %s\n bkpt #0\n .ltorg\n" % (CODE, code.replace("\n", "\n "))
    src += ".org 0x%X\n bkpt #3\n" % HARDFAULT
    src += ".org 0x%X\n %s\n .ltorg\n" % (SVCALL, svc.replace("\n", "\n ") if svc else "bkpt #11")
    src += ".org 0x%X\n bkpt #15\n" % SYSTICK
    return assemble(pre, cpu, src)


def cstr(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def main():
    pre = tools(sys.argv[1] if len(sys.argv) > 1 else "")
    out = ["// Generated by tools/gen_thumb_tests.py with arm-none-eabi-as: do not edit.", "// clang-format off", ""]
    for i, (name, cpu, code, svc, start, want) in enumerate(CASES):
        img = image(pre, cpu, code, svc)
        out.append("static const uint8_t CASE%d[%d] = {%s};" % (i, len(img), ",".join(str(x) for x in img)))
    out.append("")
    out.append("static const ThumbCase CASES[] = {")
    for i, (name, cpu, code, svc, start, want) in enumerate(CASES):
        regs = lambda d: "{" + ",".join("{%d,0x%08Xu}" % (int(k[1:]), v) for k, v in sorted(d.items()) if k[0] == "r") + "}"
        mem = "{" + ",".join("{0x%08Xu,0x%08Xu}" % (a, v) for a, v in sorted(want.get("mem", {}).items())) + "}"
        nreg = lambda d: sum(1 for k in d if k[0] == "r")
        out.append("    {%s, %s, CASE%d, sizeof CASE%d, %d, %s, %d, %s, %s, %d, %s, %d, %s}," % (
            cstr(name), "true" if cpu == "cortex-m3" else "false", i, i, nreg(start), regs(start), nreg(want), regs(want),
            cstr(want.get("flags", "")) if "flags" in want or "fault" not in want else "0", len(want.get("mem", {})), mem,
            want.get("ipsr", -1), cstr(want.get("fault", "BKPT #0"))))
    out.append("};")
    out.append("")
    out.append("static const DisasmCase DISASM[] = {")
    for cpu, asm, text in DISASM:
        b = assemble(pre, cpu, ".syntax unified\n.thumb\n.text\n %s\n" % asm)
        out.append("    {{%s}, %d, %s}," % (",".join(str(x) for x in b[:4]), len(b), cstr(text)))
    out.append("};")
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tests", "thumb_cases.h")
    open(path, "w").write("\n".join(out) + "\n")
    print("wrote", os.path.normpath(path), len(CASES), "cases,", len(DISASM), "disassembly checks")


main()
