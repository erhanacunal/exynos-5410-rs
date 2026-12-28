@ Reset path, vector table, cache maintenance by set/way and exception stubs. ARM state.
@
@ Included with `global_asm!(..., options(raw))`, so braces are plain assembly.
@
@ The Galaxy S4's bootloader (Samsung SBOOT, no source) starts the kernel of the boot
@ partition as a Linux zImage: Non-secure, MMU and D-cache off, r1 = machine type, r2 = ATAGS
@ (the vendor kernel, android_kernel_samsung_exynos5410, has no device tree for this board).
@ The vendor kernel's head.S has no HYP mode support, so SVC is what SBOOT is expected to
@ use; HYP is still handled below, because a Cortex-A15 may enter there.

.syntax unified
.arm
.arch armv7-a
.arch_extension virt
.arch_extension sec
.fpu neon-vfpv4

.equ MODE_USR, 0x10
.equ MODE_FIQ, 0x11
.equ MODE_IRQ, 0x12
.equ MODE_SVC, 0x13
.equ MODE_ABT, 0x17
.equ MODE_HYP, 0x1a
.equ MODE_UND, 0x1b
.equ MODE_MASK, 0x1f
.equ PSR_F, 1 << 6
.equ PSR_I, 1 << 7
.equ PSR_A, 1 << 8

@ Keep in sync with the ASSERTs in link.x. 0x40 is also the size of a uImage header.
.equ RELOCATE_DOWN_MIN_OFFSET, 0x40
.equ RELOCATE_UP_MIN_OFFSET, 0x1000

.equ SCTLR_M, 1 << 0
.equ SCTLR_A, 1 << 1
.equ SCTLR_C, 1 << 2
.equ SCTLR_Z, 1 << 11
.equ SCTLR_I, 1 << 12
.equ SCTLR_V, 1 << 13
.equ SCTLR_TRE, 1 << 28
.equ SCTLR_AFE, 1 << 29
.equ SCTLR_TE, 1 << 30

@ ACTLR.SMP, bit 6 on both the Cortex-A15 and the Cortex-A7 (their TRMs, 4.3.29 / 4.3.31).
@ Unlike the Cortex-A9 there is no FW bit: bit 0 of the A15's ACTLR means something else.
.equ ACTLR_SMP, 1 << 6

@ Domain 0 client, the same value as mmu.rs.
.equ DACR_DOMAIN0_CLIENT, 1
@ mmu::DACR_KERNEL and mmu::DACR_USER: the user window's domain 1 closed, then open.
.equ DACR_KERNEL, 0x1
.equ DACR_USER, 0x5

@ exceptions::ExceptionFrame, byte offsets.
.equ FRAME_D16, 64
.equ FRAME_FPSCR, 192
.equ FRAME_R, 196
.equ FRAME_RETURN, 252
.equ FRAME_SPSR, 256
.equ FRAME_SIZE, 260

@ user::Context, byte offsets (asserted there).
.equ CTX_SP, 52
.equ CTX_PC, 60
.equ CTX_D, 80

@ A core's slot in __exynos_user_slots: what enter_user keeps of the kernel.
.equ SLOT_SP, 0
.equ SLOT_CTX, 4
.equ SLOT_CPSR, 8
.equ SLOT_FPSCR, 12

@ user::Exit's reasons, as enter_user returns them.
.equ EXIT_SVC, 0
.equ EXIT_UNDEF, 1
.equ EXIT_PREFETCH, 2
.equ EXIT_DATA, 3
.equ EXIT_IRQ, 4
.equ EXIT_FIQ, 5

@ smp::CoreContext: log2 of its size, and its ready word (the rest at __exynos_core_off).
.equ CORE_CTX_SHIFT, 8
.equ CORE_CTX_READY, 0

@ UART2 UTXH (soc.rs UART2_BASE + 0x20), for the bring-up markers of secondary cores.
.equ MARKER_UTXH, 0x12C20020

.equ CPACR_CP10_CP11_FULL, 0xf << 20
.equ CPACR_ASEDIS_D32DIS, 0x3 << 30
.equ FPEXC_EN, 1 << 30

@ From HYP, drops to SVC with IRQ, FIQ and asynchronous aborts masked, continuing after
@ the macro. In any other mode it only masks them and switches to SVC. Clobbers r0.
@ `cps` must not be used to leave HYP (ARMv7-A ARM B9.1.2), hence the ERET.
.macro ENTER_SVC
    mrs     r0, cpsr
    and     r0, r0, #MODE_MASK
    cmp     r0, #MODE_HYP
    bne     1f
    mrs     r0, cpsr
    bic     r0, r0, #MODE_MASK
    orr     r0, r0, #(MODE_SVC | PSR_I | PSR_F)
    orr     r0, r0, #PSR_A
    msr     spsr_hyp, r0
    adr     r0, 2f
    msr     elr_hyp, r0
    eret
1:  cpsid   aif, #MODE_SVC
2:
.endm

@ MMU-off copy of the common CPU state setup.
.macro QUIESCE_CPU
    @ SCTLR.V=0 makes the CPU honour VBAR, TE=0 takes exceptions in ARM state.
    @ SCTLR.A=1 because unaligned accesses to the Strongly-ordered memory an MMU-off
    @ core sees are UNPREDICTABLE; now they fault precisely.
    mrc     p15, 0, r0, c1, c0, 0           @ SCTLR
    bic     r0, r0, #(SCTLR_M | SCTLR_C)
    bic     r0, r0, #(SCTLR_Z | SCTLR_I | SCTLR_V)
    bic     r0, r0, #SCTLR_TE
    orr     r0, r0, #SCTLR_A
    mcr     p15, 0, r0, c1, c0, 0
    isb
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0           @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6           @ BPIALL
    mcr     p15, 0, r0, c8, c7, 0           @ TLBIALL
    dsb
    isb
.endm

@ VFP/NEON on before any Rust runs: the hard-float ABI may use it anywhere, including
@ d16-d31, so ASEDIS and D32DIS must end up clear too. Reading CPACR back catches a Secure
@ world whose NSACR denies Non-secure access (the phone runs a TrustZone monitor,
@ CONFIG_ARM_TRUSTZONE=y); touching FPEXC then would trap, and the UND stub itself needs
@ the VFP. Branches to \fail on failure.
.macro ENABLE_VFP fail
    mrc     p15, 0, r0, c1, c0, 2           @ CPACR
    orr     r0, r0, #CPACR_CP10_CP11_FULL
    bic     r0, r0, #CPACR_ASEDIS_D32DIS
    mcr     p15, 0, r0, c1, c0, 2
    isb
    mrc     p15, 0, r0, c1, c0, 2
    tst     r0, #CPACR_ASEDIS_D32DIS
    bne     \fail
    and     r0, r0, #CPACR_CP10_CP11_FULL
    cmp     r0, #CPACR_CP10_CP11_FULL
    bne     \fail
    mov     r0, #FPEXC_EN
    vmsr    fpexc, r0
    mov     r0, #0
    vmsr    fpscr, r0
.endm

@ Last words of a secondary core that has to halt: its number, then \letter, straight to
@ the UART data register. Needs the core number in r10; clobbers r0 and r1.
.macro BOOT_MARKER letter
    movw    r0, #:lower16:MARKER_UTXH
    movt    r0, #:upper16:MARKER_UTXH
    add     r1, r10, #'0'
    strb    r1, [r0]
    mov     r1, #\letter
    strb    r1, [r0]
.endm

@ One maintenance operation by set and way (`crm` 6 invalidate, 10 clean, 14 clean and
@ invalidate) on every line of every data or unified cache level up to the Level of Coherency:
@ the loop of v7_flush_dcache_all, vendor kernel arch/arm/mm/cache-v7.S. On the Exynos 5410
@ that is the core's L1 and its cluster's L2. Uses no memory, so it works with the caches in
@ any state. Clobbers r0-r5, r7, r9-r11 and the flags: the callers save what they need.
.macro DCACHE_ALL_LEVELS name, crm
.global \name
.type \name, %function
\name:
    dmb
    mrc     p15, 1, r0, c0, c0, 1           @ CLIDR
    ands    r3, r0, #0x7000000              @ LoC
    mov     r3, r3, lsr #23                 @ LoC * 2
    beq     4f
    mov     r10, #0                         @ level * 2
1:  add     r2, r10, r10, lsr #1            @ level * 3
    mov     r1, r0, lsr r2
    and     r1, r1, #7                      @ cache type at this level
    cmp     r1, #2
    blt     3f                              @ none, or instruction only
    mcr     p15, 2, r10, c0, c0, 0          @ CSSELR
    isb
    mrc     p15, 1, r1, c0, c0, 0           @ CCSIDR
    and     r2, r1, #7
    add     r2, r2, #4                      @ set shift: log2(line bytes)
    movw    r4, #0x3ff
    ands    r4, r4, r1, lsr #3              @ highest way
    clz     r5, r4                          @ way shift
    movw    r7, #0x7fff
    ands    r7, r7, r1, lsr #13             @ highest set
2:  mov     r9, r4
5:  orr     r11, r10, r9, lsl r5
    orr     r11, r11, r7, lsl r2
    mcr     p15, 0, r11, c7, c\crm, 2
    subs    r9, r9, #1
    bge     5b
    subs    r7, r7, #1
    bge     2b
3:  add     r10, r10, #2
    cmp     r3, r10
    bgt     1b
4:  mov     r10, #0
    mcr     p15, 2, r10, c0, c0, 0          @ CSSELR back to L1 data
    dsb
    isb
    bx      lr
.size \name, . - \name
.endm

@ The same on this core's L1 data cache only, which is all a core may touch while another
@ core of its cluster uses the shared L2. Uses no memory. Clobbers r0-r5, r12 and the flags.
.macro DCACHE_L1 name, crm
.global \name
.type \name, %function
\name:
    dmb
    mov     r0, #0
    mcr     p15, 2, r0, c0, c0, 0           @ CSSELR: L1 data
    isb
    mrc     p15, 1, r0, c0, c0, 0           @ CCSIDR
    and     r1, r0, #7
    add     r1, r1, #4                      @ r1 = set shift
    ubfx    r2, r0, #3, #10                 @ r2 = way, counting down
    ubfx    r3, r0, #13, #15                @ r3 = highest set
    clz     r4, r2                          @ r4 = way shift
1:  mov     r5, r3
2:  lsl     r12, r2, r4
    orr     r12, r12, r5, lsl r1
    mcr     p15, 0, r12, c7, c\crm, 2
    subs    r5, r5, #1
    bpl     2b
    subs    r2, r2, #1
    bpl     1b
    dsb
    isb
    bx      lr
.size \name, . - \name
.endm

.pushsection .text.boot, "ax", %progbits

.global _start
.type _start, %function
_start:
    @ zImage header: the layout of the vendor kernel's arch/arm/boot/compressed/head.S
    @ (`start:`, 8 x `mov r0, r0`, a branch, then the magic, start, end and endianness
    @ words). The stock BOOT.img's kernel has the same.
    .rept 8
    mov     r0, r0
    .endr
    b       __exynos_boot                   @ 0x20
    .word   0x016f2818                      @ 0x24 zImage magic
    .word   0                               @ 0x28 start: position independent
    .word   __image_size                    @ 0x2c end: bytes in the image
    .word   0x04030201                      @ 0x30 little-endian marker

__exynos_boot:
    @ 1. Keep the bootloader's r0-r2 and the CPSR it gave us in callee-saved registers:
    @    there is no stack yet.
    mov     r4, r0
    mov     r5, r1
    mov     r6, r2
    mrs     r8, cpsr

    @ 2. SVC mode, interrupts masked, out of HYP if we were there.
    ENTER_SVC

    @ 3. Only core 0 of the cluster continues. The bootloader runs one core, so this is a
    @    safety net: other cores are started by `smp::start_cpu` at __exynos_secondary_entry.
    mrc     p15, 0, r0, c0, c0, 5           @ MPIDR
    ands    r0, r0, #0xff                   @ Aff0: the core within its cluster
    bne     __exynos_park_secondary

    @ 4. MMU and caches off. The Linux boot protocol has the bootloader leave the MMU and
    @    the D-cache off with no dirty lines, so nothing is cleaned here.
    QUIESCE_CPU

    @ Run from the link address. Only branches and PC-relative code have run so far.
    adr     r7, _start
    movw    r1, #:lower16:_start
    movt    r1, #:upper16:_start
    cmp     r7, r1
    beq     __exynos_relocated
    bhi     __exynos_relocate_down

    @ Loaded below the link address: copy upwards, last word first. The copy writes
    @ `offset` bytes above what it reads, so it never overwrites a word it has yet to read,
    @ and with offset >= RELOCATE_UP_MIN_OFFSET it never reaches this loop, which link.x
    @ keeps within the first RELOCATE_UP_MIN_OFFSET bytes.
    sub     r0, r1, r7                      @ r0 = offset
    cmp     r0, #RELOCATE_UP_MIN_OFFSET
    blo     __exynos_halt
    tst     r7, #3
    bne     __exynos_halt
    movw    r2, #:lower16:__image_size
    movt    r2, #:upper16:__image_size
    add     r0, r7, r2                      @ end of the source
    add     r1, r1, r2                      @ end of the destination
1:  ldr     r3, [r0, #-4]!
    str     r3, [r1, #-4]!
    subs    r2, r2, #4
    bhi     1b
    dsb
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0           @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6           @ BPIALL
    isb
    movw    r0, #:lower16:__exynos_relocated
    movt    r0, #:upper16:__exynos_relocated
    bx      r0
.global __exynos_relocate_up_end
__exynos_relocate_up_end:

__exynos_relocated:
    @ 5. Vector table. Nothing below is expected to fault before the stacks exist.
    movw    r0, #:lower16:__exynos_vectors
    movt    r0, #:upper16:__exynos_vectors
    mcr     p15, 0, r0, c12, c0, 0          @ VBAR
    isb

    @ 6. One stack per mode, finishing in SVC where the application runs.
    cps     #MODE_FIQ
    movw    sp, #:lower16:__fiq_stack_top
    movt    sp, #:upper16:__fiq_stack_top
    cps     #MODE_IRQ
    movw    sp, #:lower16:__irq_stack_top
    movt    sp, #:upper16:__irq_stack_top
    cps     #MODE_ABT
    movw    sp, #:lower16:__abt_stack_top
    movt    sp, #:upper16:__abt_stack_top
    cps     #MODE_UND
    movw    sp, #:lower16:__und_stack_top
    movt    sp, #:upper16:__und_stack_top
    cps     #MODE_SVC
    movw    sp, #:lower16:__svc_stack_top
    movt    sp, #:upper16:__svc_stack_top

    @ 7. Zero .bss, then keep the entry CPSR there (cpu::entry_cpsr).
    movw    r0, #:lower16:__bss_start
    movt    r0, #:upper16:__bss_start
    movw    r1, #:lower16:__bss_end
    movt    r1, #:upper16:__bss_end
    mov     r2, #0
1:  cmp     r0, r1
    strlo   r2, [r0], #4
    blo     1b
    movw    r0, #:lower16:__exynos_entry_cpsr
    movt    r0, #:upper16:__exynos_entry_cpsr
    str     r8, [r0]

    @ 8. VFP/NEON, see the macro.
    ENABLE_VFP __exynos_halt

    @ 9. Hand over to the function generated by `entry!`; it never returns.
    mov     r0, r4
    mov     r1, r5
    mov     r2, r6
    mov     r3, r7                          @ address the image was started from
    bl      __exynos_main
    b       __exynos_halt
.size _start, . - _start

@ Where the secure firmware sends a core that `smp::start_cpu` powered up (Non-secure, MMU
@ off). This core must not touch normal memory until its MMU is on: core 0 runs with caches
@ on, and may hold a stale line for anything written directly to DRAM. So the stack
@ registers are only loaded here, and first used after __exynos_mmu_on.
.global __exynos_secondary_entry
.type __exynos_secondary_entry, %function
__exynos_secondary_entry:
    ENTER_SVC
    QUIESCE_CPU

    mrc     p15, 0, r0, c0, c0, 5           @ MPIDR
    and     r10, r0, #0xff                  @ core within the cluster
    cmp     r10, #0
    beq     __exynos_halt
    cmp     r10, #4
    bhs     __exynos_halt

    movw    r0, #:lower16:__exynos_vectors
    movt    r0, #:upper16:__exynos_vectors
    mcr     p15, 0, r0, c12, c0, 0          @ VBAR
    isb

    movw    r0, #:lower16:__stacks_per_cpu
    movt    r0, #:upper16:__stacks_per_cpu
    mul     r2, r0, r10                     @ this core's offset from core 0's block
    cps     #MODE_FIQ
    movw    sp, #:lower16:__fiq_stack_top
    movt    sp, #:upper16:__fiq_stack_top
    add     sp, sp, r2
    cps     #MODE_IRQ
    movw    sp, #:lower16:__irq_stack_top
    movt    sp, #:upper16:__irq_stack_top
    add     sp, sp, r2
    cps     #MODE_ABT
    movw    sp, #:lower16:__abt_stack_top
    movt    sp, #:upper16:__abt_stack_top
    add     sp, sp, r2
    cps     #MODE_UND
    movw    sp, #:lower16:__und_stack_top
    movt    sp, #:upper16:__und_stack_top
    add     sp, sp, r2
    cps     #MODE_SVC
    movw    sp, #:lower16:__svc_stack_top
    movt    sp, #:upper16:__svc_stack_top
    add     sp, sp, r2

    ENABLE_VFP __exynos_secondary_no_vfp

    @ Its own L1 is worthless (the L2 is shared and in use: left alone).
    bl      __exynos_dcache_inv_l1
    bl      __exynos_mmu_on
    cmp     r0, #0
    bne     __exynos_secondary_no_smp

    @ A core `smp::off_this_core` turned off goes back to where it was, before anything is
    @ written to the stacks: they still hold what it was doing.
    movw    r8, #:lower16:__exynos_core_contexts_addr
    movt    r8, #:upper16:__exynos_core_contexts_addr
    ldr     r8, [r8]
    add     r8, r8, r10, lsl #CORE_CTX_SHIFT
    ldr     r0, [r8, #CORE_CTX_READY]
    cmp     r0, #1
    beq     __exynos_core_resume

    mov     r0, r10
    bl      __exynos_secondary_rust
    b       __exynos_halt
.size __exynos_secondary_entry, . - __exynos_secondary_entry

@ A core turned off and on again (`smp::off_this_core`). Its context, 256 bytes per core at
@ __exynos_core_contexts_addr: `smp::CoreContext`.
.equ CORE_CTX_SP, 4
.equ CORE_CTX_LR, 8
.equ CORE_CTX_CPSR, 12
.equ CORE_CTX_R4, 16
.equ CORE_CTX_D8, 48
.equ CORE_CTX_FPSCR, 112
.equ CORE_CTX_SVC, 116                      @ sp, lr, spsr
.equ CORE_CTX_SYS, 128                      @ sp, lr
.equ CORE_CTX_SPSR, 136
.equ CORE_CTX_CP15, 140                     @ TTBCR, TTBR1, TTBR0, CONTEXTIDR, DACR
.equ CORE_CTX_TPIDR, 160                    @ TPIDRURW, TPIDRURO, TPIDRPRW
.equ CORE_CTX_CPACR, 172

@ __exynos_core_off(context r0, PMU configuration register r1), IRQ and FIQ masked, in an
@ exception mode, this core's GIC interface off: saves what a call keeps, the banked registers
@ of the interrupted thread and the CP15 state, then leaves coherency and turns the core off, as
@ the vendor kernel's `platform_cpu_die` (hotplug.c). Returns once the core is started again at
@ __exynos_secondary_entry.
.global __exynos_core_off
.type __exynos_core_off, %function
__exynos_core_off:
    str     sp, [r0, #CORE_CTX_SP]
    str     lr, [r0, #CORE_CTX_LR]
    mrs     r2, cpsr
    str     r2, [r0, #CORE_CTX_CPSR]
    mrs     r3, spsr
    str     r3, [r0, #CORE_CTX_SPSR]
    add     r3, r0, #CORE_CTX_R4
    stmia   r3, {r4-r11}
    add     r3, r0, #CORE_CTX_D8
    vstmia  r3, {d8-d15}
    vmrs    r3, fpscr
    str     r3, [r0, #CORE_CTX_FPSCR]
    cps     #MODE_SVC
    mrs     r3, spsr
    str     sp, [r0, #CORE_CTX_SVC]
    str     lr, [r0, #CORE_CTX_SVC + 4]
    str     r3, [r0, #CORE_CTX_SVC + 8]
    cps     #0x1f                           @ System: user mode's sp and lr
    str     sp, [r0, #CORE_CTX_SYS]
    str     lr, [r0, #CORE_CTX_SYS + 4]
    msr     cpsr_c, r2
    mrc     p15, 0, r3, c2, c0, 2           @ TTBCR
    str     r3, [r0, #CORE_CTX_CP15]
    mrc     p15, 0, r3, c2, c0, 1           @ TTBR1
    str     r3, [r0, #CORE_CTX_CP15 + 4]
    mrc     p15, 0, r3, c2, c0, 0           @ TTBR0
    str     r3, [r0, #CORE_CTX_CP15 + 8]
    mrc     p15, 0, r3, c13, c0, 1          @ CONTEXTIDR
    str     r3, [r0, #CORE_CTX_CP15 + 12]
    mrc     p15, 0, r3, c3, c0, 0           @ DACR
    str     r3, [r0, #CORE_CTX_CP15 + 16]
    mrc     p15, 0, r3, c13, c0, 2          @ TPIDRURW
    str     r3, [r0, #CORE_CTX_TPIDR]
    mrc     p15, 0, r3, c13, c0, 3          @ TPIDRURO
    str     r3, [r0, #CORE_CTX_TPIDR + 4]
    mrc     p15, 0, r3, c13, c0, 4          @ TPIDRPRW
    str     r3, [r0, #CORE_CTX_TPIDR + 8]
    mrc     p15, 0, r3, c1, c0, 2           @ CPACR
    str     r3, [r0, #CORE_CTX_CPACR]
    dmb
    mov     r3, #1
    str     r3, [r0, #CORE_CTX_READY]
    dsb

    @ From here to the end no normal memory is touched: cpu_enter_lowpower_a15.
    mov     r6, r1
    clrex
    mrc     p15, 0, r0, c1, c0, 0           @ SCTLR
    bic     r0, r0, #SCTLR_C
    mcr     p15, 0, r0, c1, c0, 0
    isb
    bl      __exynos_dcache_flush_l1
    mrc     p15, 0, r0, c1, c0, 1           @ ACTLR
    bic     r0, r0, #ACTLR_SMP
    mcr     p15, 0, r0, c1, c0, 1
    isb
    dsb
    mov     r0, #0
    str     r0, [r6]                        @ off at the next wfi
    dsb
1:  wfi
    b       1b
.size __exynos_core_off, . - __exynos_core_off

@ From __exynos_secondary_entry, MMU and caches on, r8 = the context: returns from
@ __exynos_core_off.
.type __exynos_core_resume, %function
__exynos_core_resume:
    mov     r0, r8
    ldr     r1, [r0, #CORE_CTX_CP15]
    mcr     p15, 0, r1, c2, c0, 2           @ TTBCR
    ldr     r1, [r0, #CORE_CTX_CP15 + 4]
    mcr     p15, 0, r1, c2, c0, 1           @ TTBR1
    ldr     r1, [r0, #CORE_CTX_CP15 + 8]
    mcr     p15, 0, r1, c2, c0, 0           @ TTBR0
    ldr     r1, [r0, #CORE_CTX_CP15 + 12]
    mcr     p15, 0, r1, c13, c0, 1          @ CONTEXTIDR
    ldr     r1, [r0, #CORE_CTX_CP15 + 16]
    mcr     p15, 0, r1, c3, c0, 0           @ DACR
    ldr     r1, [r0, #CORE_CTX_TPIDR]
    mcr     p15, 0, r1, c13, c0, 2
    ldr     r1, [r0, #CORE_CTX_TPIDR + 4]
    mcr     p15, 0, r1, c13, c0, 3
    ldr     r1, [r0, #CORE_CTX_TPIDR + 8]
    mcr     p15, 0, r1, c13, c0, 4
    ldr     r1, [r0, #CORE_CTX_CPACR]
    mcr     p15, 0, r1, c1, c0, 2
    mov     r1, #0
    mcr     p15, 0, r1, c8, c7, 0           @ TLBIALL
    mcr     p15, 0, r1, c7, c5, 6           @ BPIALL
    dsb
    isb
    cps     #0x1f
    ldr     sp, [r0, #CORE_CTX_SYS]
    ldr     lr, [r0, #CORE_CTX_SYS + 4]
    cps     #MODE_SVC
    ldr     sp, [r0, #CORE_CTX_SVC]
    ldr     lr, [r0, #CORE_CTX_SVC + 4]
    ldr     r1, [r0, #CORE_CTX_SVC + 8]
    msr     spsr_cxsf, r1
    ldr     r1, [r0, #CORE_CTX_CPSR]
    msr     cpsr_c, r1
    ldr     r1, [r0, #CORE_CTX_SPSR]
    msr     spsr_cxsf, r1
    ldr     r3, [r0, #CORE_CTX_FPSCR]
    vmsr    fpscr, r3
    add     r3, r0, #CORE_CTX_D8
    vldmia  r3, {d8-d15}
    add     r3, r0, #CORE_CTX_R4
    ldmia   r3, {r4-r11}
    ldr     sp, [r0, #CORE_CTX_SP]
    ldr     lr, [r0, #CORE_CTX_LR]
    dmb
    mov     r1, #0
    str     r1, [r0, #CORE_CTX_READY]
    bx      lr
.size __exynos_core_resume, . - __exynos_core_resume

__exynos_secondary_no_vfp:
    BOOT_MARKER 'V'
    b       __exynos_halt

@ Entry of a core of the Cortex-A7 cluster, started by `kfc::start_core` from the other
@ cluster. The two clusters' caches are not coherent with each other (no CCI snoops on this
@ phone's kernel), so this core runs with its MMU and data cache off: every load and store
@ goes to DRAM. Only the instruction cache is turned on, the code being read only. Writes
@ `<n>K` to the UART on arrival. Stacks: block 4 + n.
.global __exynos_kfc_entry
.type __exynos_kfc_entry, %function
__exynos_kfc_entry:
    ENTER_SVC
    QUIESCE_CPU

    mrc     p15, 0, r0, c0, c0, 5           @ MPIDR
    and     r10, r0, #0xff                  @ core within the cluster
    BOOT_MARKER 'K'
    cmp     r10, #4
    bhs     __exynos_halt

    movw    r0, #:lower16:__exynos_vectors
    movt    r0, #:upper16:__exynos_vectors
    mcr     p15, 0, r0, c12, c0, 0          @ VBAR
    isb

    movw    r0, #:lower16:__stacks_per_cpu
    movt    r0, #:upper16:__stacks_per_cpu
    add     r1, r10, #4
    mul     r2, r0, r1                      @ block 4 + n
    cps     #MODE_FIQ
    movw    sp, #:lower16:__fiq_stack_top
    movt    sp, #:upper16:__fiq_stack_top
    add     sp, sp, r2
    cps     #MODE_IRQ
    movw    sp, #:lower16:__irq_stack_top
    movt    sp, #:upper16:__irq_stack_top
    add     sp, sp, r2
    cps     #MODE_ABT
    movw    sp, #:lower16:__abt_stack_top
    movt    sp, #:upper16:__abt_stack_top
    add     sp, sp, r2
    cps     #MODE_UND
    movw    sp, #:lower16:__und_stack_top
    movt    sp, #:upper16:__und_stack_top
    add     sp, sp, r2
    cps     #MODE_SVC
    movw    sp, #:lower16:__svc_stack_top
    movt    sp, #:upper16:__svc_stack_top
    add     sp, sp, r2

    ENABLE_VFP __exynos_secondary_no_vfp

    mrc     p15, 0, r0, c1, c0, 0           @ SCTLR
    orr     r0, r0, #(SCTLR_Z | SCTLR_I)
    mcr     p15, 0, r0, c1, c0, 0
    isb

    mov     r0, r10
    bl      __exynos_kfc_rust
    b       __exynos_halt
.size __exynos_kfc_entry, . - __exynos_kfc_entry

__exynos_secondary_no_smp:
    BOOT_MARKER 'S'
    b       __exynos_halt

@ Turns on this core's MMU and caches over the shared table, from any core, with the data
@ caches already invalidated by the caller. Returns r0 = 0, or r0 = 1 without touching the
@ MMU if ACTLR.SMP cannot be set. Uses no stack. Clobbers r0-r2.
.global __exynos_mmu_on
.type __exynos_mmu_on, %function
__exynos_mmu_on:
    @ Join coherency before the caches come on. Written only if it changes, as the vendor
    @ kernel's proc-v7.S __v7_setup does: NSACR.NS_SMP decides whether Non-secure may write
    @ it at all, and the firmware may have set it already.
    mrc     p15, 0, r0, c1, c0, 1           @ ACTLR
    orr     r1, r0, #ACTLR_SMP
    cmp     r1, r0
    mcrne   p15, 0, r1, c1, c0, 1
    isb
    mrc     p15, 0, r0, c1, c0, 1
    tst     r0, #ACTLR_SMP
    moveq   r0, #1
    bxeq    lr

    @ TTBCR 0 = short descriptors, TTBR0 for all addresses; domain 0 client; TTBR0
    @ attributes 0 = non-cacheable walks, the table is never written.
    movw    r1, #:lower16:__exynos_mmu_table_addr
    movt    r1, #:upper16:__exynos_mmu_table_addr
    ldr     r1, [r1]
    mov     r0, #0
    mov     r2, #DACR_DOMAIN0_CLIENT
    mcr     p15, 0, r0, c2, c0, 2           @ TTBCR
    mcr     p15, 0, r2, c3, c0, 0           @ DACR
    mcr     p15, 0, r1, c2, c0, 0           @ TTBR0
    mcr     p15, 0, r0, c13, c0, 1          @ CONTEXTIDR
    mcr     p15, 0, r0, c7, c5, 0           @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6           @ BPIALL
    mcr     p15, 0, r0, c8, c7, 0           @ TLBIALL
    dsb
    isb
    mrc     p15, 0, r1, c1, c0, 0           @ SCTLR
    bic     r1, r1, #(SCTLR_TRE | SCTLR_AFE)
    orr     r1, r1, #(SCTLR_M | SCTLR_C)
    orr     r1, r1, #(SCTLR_Z | SCTLR_I)
    mcr     p15, 0, r1, c1, c0, 0
    isb
    mov     r0, #0
    bx      lr
.size __exynos_mmu_on, . - __exynos_mmu_on

@ The cluster switch (`switcher`). A context, 128 bytes per logical core n at
@ __exynos_switch_contexts + 128 n: sp, lr, r4-r11, d8-d15, FPSCR, then the ready word.
.equ SWITCH_CTX_SP, 0
.equ SWITCH_CTX_LR, 4
.equ SWITCH_CTX_R4, 8
.equ SWITCH_CTX_D8, 40
.equ SWITCH_CTX_FPSCR, 104
.equ SWITCH_CTX_READY, 108
.equ SWITCH_READY_MAGIC, 0x5357
.equ SWITCH_CTX_SHIFT, 7

@ u32 __exynos_switch_suspend(context r0, finish r1, stack top r2): saves the callee-saved
@ state as a call would leave it, then calls finish(context) on the given stack; finish never
@ returns. The inbound core comes back out of this function through __exynos_switch_resume,
@ with r0 = 1.
.global __exynos_switch_suspend
.type __exynos_switch_suspend, %function
__exynos_switch_suspend:
    str     sp, [r0, #SWITCH_CTX_SP]
    str     lr, [r0, #SWITCH_CTX_LR]
    add     r3, r0, #SWITCH_CTX_R4
    stmia   r3, {r4-r11}
    add     r3, r0, #SWITCH_CTX_D8
    vstmia  r3, {d8-d15}
    vmrs    r3, fpscr
    str     r3, [r0, #SWITCH_CTX_FPSCR]
    mov     sp, r2
    blx     r1
    b       __exynos_halt
.size __exynos_switch_suspend, . - __exynos_switch_suspend

@ Where the firmware sends the inbound core of a cluster switch (SYSRAM + 0x18). MMU off, any
@ cluster. Waits for its logical core's context to be ready (read from DRAM, the caches off),
@ sets up what a fresh core needs (vectors, the mode stacks of block 4 * cluster + n, VFP),
@ invalidates this cluster's caches (nothing on it uses them: its other cores are off or run
@ uncached), turns the MMU on, and returns from __exynos_switch_suspend.
.global __exynos_switch_entry
.type __exynos_switch_entry, %function
__exynos_switch_entry:
    ENTER_SVC
    QUIESCE_CPU

    mrc     p15, 0, r0, c0, c0, 5           @ MPIDR
    and     r10, r0, #0xff                  @ core within the cluster
    ubfx    r9, r0, #8, #4                  @ cluster
    BOOT_MARKER 'W'
    cmp     r10, #4
    bhs     __exynos_halt

    movw    r8, #:lower16:__exynos_switch_contexts_addr
    movt    r8, #:upper16:__exynos_switch_contexts_addr
    ldr     r8, [r8]
    add     r8, r8, r10, lsl #SWITCH_CTX_SHIFT
    movw    r1, #SWITCH_READY_MAGIC
1:  ldr     r0, [r8, #SWITCH_CTX_READY]
    cmp     r0, r1
    bne     1b

    movw    r0, #:lower16:__exynos_vectors
    movt    r0, #:upper16:__exynos_vectors
    mcr     p15, 0, r0, c12, c0, 0          @ VBAR
    isb

    movw    r0, #:lower16:__stacks_per_cpu
    movt    r0, #:upper16:__stacks_per_cpu
    add     r1, r10, r9, lsl #2
    mul     r2, r0, r1                      @ block 4 * cluster + n
    cps     #MODE_FIQ
    movw    sp, #:lower16:__fiq_stack_top
    movt    sp, #:upper16:__fiq_stack_top
    add     sp, sp, r2
    cps     #MODE_IRQ
    movw    sp, #:lower16:__irq_stack_top
    movt    sp, #:upper16:__irq_stack_top
    add     sp, sp, r2
    cps     #MODE_ABT
    movw    sp, #:lower16:__abt_stack_top
    movt    sp, #:upper16:__abt_stack_top
    add     sp, sp, r2
    cps     #MODE_UND
    movw    sp, #:lower16:__und_stack_top
    movt    sp, #:upper16:__und_stack_top
    add     sp, sp, r2
    cps     #MODE_SVC

    ENABLE_VFP __exynos_secondary_no_vfp

    bl      __exynos_dcache_inv_all
    bl      __exynos_mmu_on
    cmp     r0, #0
    bne     __exynos_secondary_no_smp
    BOOT_MARKER 'M'

    mov     r0, r8
    ldr     r3, [r0, #SWITCH_CTX_FPSCR]
    vmsr    fpscr, r3
    add     r3, r0, #SWITCH_CTX_D8
    vldmia  r3, {d8-d15}
    add     r3, r0, #SWITCH_CTX_R4
    ldmia   r3, {r4-r11}
    ldr     sp, [r0, #SWITCH_CTX_SP]
    ldr     lr, [r0, #SWITCH_CTX_LR]
    mov     r0, #1
    bx      lr
.size __exynos_switch_entry, . - __exynos_switch_entry

@ Suspend to RAM (`suspend`). The context, `suspend::Context`: what a function call keeps
@ (sp, lr, r4-r11, d8-d15, FPSCR), then the CP15 state the MMU and the threads use.
.equ SLEEP_CTX_SP, 0
.equ SLEEP_CTX_LR, 4
.equ SLEEP_CTX_R4, 8
.equ SLEEP_CTX_D8, 40
.equ SLEEP_CTX_FPSCR, 104
.equ SLEEP_CTX_SCTLR, 108
.equ SLEEP_CTX_TTBR0, 112
.equ SLEEP_CTX_TTBR1, 116
.equ SLEEP_CTX_TTBCR, 120
.equ SLEEP_CTX_DACR, 124
.equ SLEEP_CTX_CONTEXTIDR, 128
.equ SLEEP_CTX_TPIDRURW, 132
.equ SLEEP_CTX_TPIDRURO, 136
.equ SLEEP_CTX_TPIDRPRW, 140
.equ SLEEP_CTX_CPACR, 144

@ u32 __exynos_sleep_suspend(context r0, finish r1): saves the state above as a call would
@ leave it, then calls finish(context) on the same stack. If finish returns (the chip did not
@ sleep), returns 0. After a sleep the core comes back out of this function through
@ __exynos_sleep_resume, with r0 = 1.
.global __exynos_sleep_suspend
.type __exynos_sleep_suspend, %function
__exynos_sleep_suspend:
    str     sp, [r0, #SLEEP_CTX_SP]
    str     lr, [r0, #SLEEP_CTX_LR]
    add     r3, r0, #SLEEP_CTX_R4
    stmia   r3, {r4-r11}
    add     r3, r0, #SLEEP_CTX_D8
    vstmia  r3, {d8-d15}
    vmrs    r3, fpscr
    str     r3, [r0, #SLEEP_CTX_FPSCR]
    mrc     p15, 0, r3, c1, c0, 0           @ SCTLR
    str     r3, [r0, #SLEEP_CTX_SCTLR]
    mrc     p15, 0, r3, c2, c0, 0           @ TTBR0
    str     r3, [r0, #SLEEP_CTX_TTBR0]
    mrc     p15, 0, r3, c2, c0, 1           @ TTBR1
    str     r3, [r0, #SLEEP_CTX_TTBR1]
    mrc     p15, 0, r3, c2, c0, 2           @ TTBCR
    str     r3, [r0, #SLEEP_CTX_TTBCR]
    mrc     p15, 0, r3, c3, c0, 0           @ DACR
    str     r3, [r0, #SLEEP_CTX_DACR]
    mrc     p15, 0, r3, c13, c0, 1          @ CONTEXTIDR
    str     r3, [r0, #SLEEP_CTX_CONTEXTIDR]
    mrc     p15, 0, r3, c13, c0, 2          @ TPIDRURW
    str     r3, [r0, #SLEEP_CTX_TPIDRURW]
    mrc     p15, 0, r3, c13, c0, 3          @ TPIDRURO
    str     r3, [r0, #SLEEP_CTX_TPIDRURO]
    mrc     p15, 0, r3, c13, c0, 4          @ TPIDRPRW
    str     r3, [r0, #SLEEP_CTX_TPIDRPRW]
    mrc     p15, 0, r3, c1, c0, 2           @ CPACR
    str     r3, [r0, #SLEEP_CTX_CPACR]
    mov     r4, r0                          @ finish keeps r4 (AAPCS)
    blx     r1
    ldr     lr, [r4, #SLEEP_CTX_LR]
    ldr     r4, [r4, #SLEEP_CTX_R4]
    mov     r0, #0
    bx      lr
.size __exynos_sleep_suspend, . - __exynos_sleep_suspend

@ The vendor kernel's sleep magic (plat-s5p/sleep.S): the word before the resume entry, for
@ the bootloader to check that an image is there to resume to.
    .p2align 2
    .word   0x2bedf00d

@ Where the secure firmware sends the core that wakes from sleep (INFORM0 of the Non-secure
@ SYSRAM page, `suspend`). MMU off. Sets up what a fresh core needs (vectors, the mode stacks of
@ block 4 * cluster + n, VFP), invalidates the cluster's caches (it was powered off: nothing in
@ them), turns the MMU on, puts the CP15 state back, and returns from __exynos_sleep_suspend
@ with r0 = 1. Marks its way on the UART, unwaited (`R` at the entry, `M` with the MMU on): seen
@ only if the bootloader left the console set up.
.global __exynos_sleep_resume
.type __exynos_sleep_resume, %function
@ A character into the console's transmit register (UART2's UTXH), unwaited: where the resume
@ got to, if the UART still has the settings the bootloader gave it. r0, r1.
.macro SLEEP_MARK char
    movw    r0, #0x0020
    movt    r0, #0x12C2
    mov     r1, #\char
    str     r1, [r0]
.endm

__exynos_sleep_resume:
    SLEEP_MARK 'R'
    ENTER_SVC
    QUIESCE_CPU

    mrc     p15, 0, r0, c0, c0, 5           @ MPIDR
    and     r10, r0, #0xff                  @ core within the cluster
    ubfx    r9, r0, #8, #4                  @ cluster
    cmp     r10, #4
    bhs     __exynos_halt

    movw    r0, #:lower16:__exynos_vectors
    movt    r0, #:upper16:__exynos_vectors
    mcr     p15, 0, r0, c12, c0, 0          @ VBAR
    isb

    movw    r0, #:lower16:__stacks_per_cpu
    movt    r0, #:upper16:__stacks_per_cpu
    add     r1, r10, r9, lsl #2
    mul     r2, r0, r1                      @ block 4 * cluster + n
    cps     #MODE_FIQ
    movw    sp, #:lower16:__fiq_stack_top
    movt    sp, #:upper16:__fiq_stack_top
    add     sp, sp, r2
    cps     #MODE_IRQ
    movw    sp, #:lower16:__irq_stack_top
    movt    sp, #:upper16:__irq_stack_top
    add     sp, sp, r2
    cps     #MODE_ABT
    movw    sp, #:lower16:__abt_stack_top
    movt    sp, #:upper16:__abt_stack_top
    add     sp, sp, r2
    cps     #MODE_UND
    movw    sp, #:lower16:__und_stack_top
    movt    sp, #:upper16:__und_stack_top
    add     sp, sp, r2
    cps     #MODE_SVC

    ENABLE_VFP __exynos_halt

    bl      __exynos_dcache_inv_all
    bl      __exynos_mmu_on
    cmp     r0, #0
    bne     __exynos_halt
    SLEEP_MARK 'M'

    movw    r0, #:lower16:__exynos_sleep_context_addr
    movt    r0, #:upper16:__exynos_sleep_context_addr
    ldr     r0, [r0]
    ldr     r1, [r0, #SLEEP_CTX_TTBCR]
    mcr     p15, 0, r1, c2, c0, 2
    ldr     r1, [r0, #SLEEP_CTX_TTBR1]
    mcr     p15, 0, r1, c2, c0, 1
    ldr     r1, [r0, #SLEEP_CTX_TTBR0]
    mcr     p15, 0, r1, c2, c0, 0
    ldr     r1, [r0, #SLEEP_CTX_CONTEXTIDR]
    mcr     p15, 0, r1, c13, c0, 1
    ldr     r1, [r0, #SLEEP_CTX_DACR]
    mcr     p15, 0, r1, c3, c0, 0
    ldr     r1, [r0, #SLEEP_CTX_TPIDRURW]
    mcr     p15, 0, r1, c13, c0, 2
    ldr     r1, [r0, #SLEEP_CTX_TPIDRURO]
    mcr     p15, 0, r1, c13, c0, 3
    ldr     r1, [r0, #SLEEP_CTX_TPIDRPRW]
    mcr     p15, 0, r1, c13, c0, 4
    mov     r1, #0
    mcr     p15, 0, r1, c8, c7, 0           @ TLBIALL
    mcr     p15, 0, r1, c7, c5, 0           @ ICIALLU
    mcr     p15, 0, r1, c7, c5, 6           @ BPIALL
    dsb
    isb
    ldr     r1, [r0, #SLEEP_CTX_SCTLR]
    mcr     p15, 0, r1, c1, c0, 0
    isb

    ldr     r3, [r0, #SLEEP_CTX_FPSCR]
    vmsr    fpscr, r3
    add     r3, r0, #SLEEP_CTX_D8
    vldmia  r3, {d8-d15}
    add     r3, r0, #SLEEP_CTX_R4
    ldmia   r3, {r4-r11}
    ldr     sp, [r0, #SLEEP_CTX_SP]
    ldr     lr, [r0, #SLEEP_CTX_LR]
    mov     r0, #1
    bx      lr
.size __exynos_sleep_resume, . - __exynos_sleep_resume

DCACHE_ALL_LEVELS __exynos_dcache_inv_all, 6
DCACHE_ALL_LEVELS __exynos_dcache_clean_all, 10
DCACHE_ALL_LEVELS __exynos_dcache_flush_all, 14
DCACHE_L1 __exynos_dcache_inv_l1, 6
DCACHE_L1 __exynos_dcache_flush_l1, 14

.type __exynos_park_secondary, %function
__exynos_park_secondary:
    wfe
    b       __exynos_park_secondary
.size __exynos_park_secondary, . - __exynos_park_secondary

.global __exynos_halt
.type __exynos_halt, %function
__exynos_halt:
    wfi
    b       __exynos_halt
.size __exynos_halt, . - __exynos_halt

.popsection

@ Copies the image down to its link address, then continues there. Placed last in the
@ image by link.x: with a downward copy the destination stops `start - link` bytes below
@ the end of the source, so a large enough offset leaves this tail intact.
.pushsection .relocate_code, "ax", %progbits

.type __exynos_relocate_down, %function
__exynos_relocate_down:
    sub     r0, r7, r1                      @ r7 = source, r1 = destination
    cmp     r0, #RELOCATE_DOWN_MIN_OFFSET
    blo     __exynos_halt                   @ the copy would overwrite its own loop
    tst     r7, #3
    bne     __exynos_halt
    movw    r2, #:lower16:__image_size
    movt    r2, #:upper16:__image_size
    mov     r0, r7
.global __exynos_relocate_tail
__exynos_relocate_tail:
    ldr     r3, [r0], #4
    str     r3, [r1], #4
    subs    r2, r2, #4
    bhi     __exynos_relocate_tail
    dsb
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0           @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6           @ BPIALL
    isb
    movw    r0, #:lower16:__exynos_relocated
    movt    r0, #:upper16:__exynos_relocated
    bx      r0
.size __exynos_relocate_down, . - __exynos_relocate_down

.popsection

.pushsection .text.vectors, "ax", %progbits

.p2align 5
.global __exynos_vectors
.type __exynos_vectors, %object
__exynos_vectors:
    b       _start                          @ 0x00 reset
    b       __exynos_exc_undef              @ 0x04 undefined instruction
    b       __exynos_exc_svc                @ 0x08 supervisor call
    b       __exynos_exc_prefetch_abort     @ 0x0c prefetch abort
    b       __exynos_exc_data_abort         @ 0x10 data abort
    b       .                               @ 0x14 reserved
    b       __exynos_exc_irq                @ 0x18 IRQ
    b       __exynos_exc_fiq                @ 0x1c FIQ
.size __exynos_vectors, . - __exynos_vectors

@ \reg = this core's slot in __exynos_user_slots (by its number in the cluster); clobbers \tmp.
.macro USER_SLOT reg, tmp
    mrc     p15, 0, \tmp, c0, c0, 5        @ MPIDR
    and     \tmp, \tmp, #3
    movw    \reg, #:lower16:__exynos_user_slots
    movt    \reg, #:upper16:__exynos_user_slots
    add     \reg, \reg, \tmp, lsl #4
.endm

@ Builds the `ExceptionFrame` (see exceptions.rs), calls `\handler(&mut frame)` and resumes
@ at frame.return_addr with frame.spsr. `\adjust` turns the banked LR into that address.
@ From user mode (user.rs) the user window is closed first (DACR) and the kernel's FPSCR put
@ back; `\handler` is called only if `\from_user` (an interrupt is the kernel's wherever it
@ lands), then the process's registers go to its context and enter_user returns `\reason` to
@ the kernel: __exynos_user_exit.
.macro EXCEPTION_STUB label, adjust, mode, handler, reason, from_user
.type \label, %function
\label:
    sub     lr, lr, #\adjust
    srsdb   sp!, #\mode                     @ push return_addr, spsr
    push    {r0-r12, lr}
    vmrs    r0, fpscr
    push    {r0}
    vpush   {d16-d31}                       @ AAPCS caller-saved, used by generated code
    vpush   {d0-d7}
    mov     r0, sp                          @ argument: frame pointer
    mov     r4, sp                          @ callee-saved copy of the frame pointer
    ldr     r1, [sp, #FRAME_SPSR]
    and     r1, r1, #0x1f
    cmp     r1, #MODE_USR
    beq     1f
    bic     sp, sp, #7                      @ AAPCS: 8-byte aligned at the call
    bl      \handler
    mov     sp, r4
    vpop    {d0-d7}
    vpop    {d16-d31}
    pop     {r0}
    vmsr    fpscr, r0
    pop     {r0-r12, lr}
    clrex                                   @ the interrupted LDREX must not succeed
    rfeia   sp!
1:  mov     r1, #DACR_KERNEL
    mcr     p15, 0, r1, c3, c0, 0           @ DACR: the user window closed
    isb
    USER_SLOT r5, r1
    ldr     r1, [r5, #SLOT_FPSCR]
    vmsr    fpscr, r1
.if \from_user
    bic     sp, sp, #7
    bl      \handler
.endif
    mov     r1, #\reason
    b       __exynos_user_exit
.size \label, . - \label
.endm

@ Banked LR offsets (ARMv7-A ARM, exception return table):
@   UND, SVC: LR already holds the next instruction.
@   prefetch abort: LR-4 is the faulting instruction.
@   data abort: LR-8 is the faulting instruction.
@   IRQ, FIQ: LR-4 is the instruction to resume.
EXCEPTION_STUB __exynos_exc_undef,          0, MODE_UND, handle_undef,          EXIT_UNDEF,    0
EXCEPTION_STUB __exynos_exc_svc,            0, MODE_SVC, handle_svc,            EXIT_SVC,      0
EXCEPTION_STUB __exynos_exc_prefetch_abort, 4, MODE_ABT, handle_prefetch_abort, EXIT_PREFETCH, 0
EXCEPTION_STUB __exynos_exc_data_abort,     8, MODE_ABT, handle_data_abort,     EXIT_DATA,     0
EXCEPTION_STUB __exynos_exc_irq,            4, MODE_IRQ, handle_irq,            EXIT_IRQ,      1
EXCEPTION_STUB __exynos_exc_fiq,            4, MODE_FIQ, handle_fiq,            EXIT_FIQ,      1

@ user::enter_user: r0 = the process's Context. Keeps the kernel's callee-saved registers on
@ its SVC stack and the stack, the context, CPSR and FPSCR in this core's slot, loads the
@ process's registers and returns to user mode. Comes back (to the caller of this, through
@ __exynos_user_exit) with r0 = the reason, when an exception takes the core from the process.
.global __exynos_enter_user
.type __exynos_enter_user, %function
__exynos_enter_user:
    push    {r4-r12, lr}                    @ r12 too: the stack stays 8-byte aligned
    vpush   {d8-d15}
    USER_SLOT r5, r1
    mrs     r2, cpsr
    vmrs    r3, fpscr
    cpsid   if                              @ till the rfe: nothing may see half a process
    str     sp, [r5, #SLOT_SP]
    str     r0, [r5, #SLOT_CTX]
    str     r2, [r5, #SLOT_CPSR]
    str     r3, [r5, #SLOT_FPSCR]
    add     r1, r0, #CTX_SP
    ldm     r1, {sp, lr}^                   @ the user mode's banked SP and LR
    nop                                     @ no banked register read right after an LDM ^
    add     r1, r0, #CTX_D
    vldmia  r1!, {d0-d15}
    vldmia  r1, {d16-d31}
    ldr     r1, [r0, #(CTX_D - 12)]         @ ctx.fpscr
    vmsr    fpscr, r1
    mov     r1, #DACR_USER
    mcr     p15, 0, r1, c3, c0, 0           @ DACR: the user window open
    isb
    add     lr, r0, #CTX_PC                 @ pc, then cpsr: what rfe loads
    ldm     r0, {r0-r12}
    clrex
    rfeia   lr
.size __exynos_enter_user, . - __exynos_enter_user

@ From an exception stub, in its mode with IRQ masked: r4 = the frame on that mode's stack,
@ r5 = this core's slot, r1 = the reason. The process's registers into its context (the
@ frame's, its banked SP and LR, d8-d15 still in the registers, the fault's status and
@ address), the mode's stack as before the exception, then back in SVC mode on the kernel's
@ stack, returning from __exynos_enter_user with r0 = the reason.
.type __exynos_user_exit, %function
__exynos_user_exit:
    ldr     r0, [r5, #SLOT_CTX]
    add     r2, r4, #FRAME_R
    mov     r3, r0
    ldm     r2!, {r6-r12}                   @ r0-r6
    stm     r3!, {r6-r12}
    ldm     r2!, {r6-r11}                   @ r7-r12
    stm     r3!, {r6-r11}
    stm     r3, {sp, lr}^                   @ the user mode's banked SP and LR
    cmp     r1, #EXIT_FIQ                   @ FIQ mode banks r8-r12: the frame has its own
    addeq   r6, r0, #32
    stmeq   r6, {r8-r12}^
    add     r3, r3, #8
    ldr     r6, [r4, #FRAME_RETURN]
    ldr     r7, [r4, #FRAME_SPSR]
    ldr     r8, [r4, #FRAME_FPSCR]
    stm     r3!, {r6-r8}                    @ pc, cpsr, fpscr
    mov     r6, #0
    mov     r7, #0
    cmp     r1, #EXIT_PREFETCH
    mrceq   p15, 0, r6, c5, c0, 1           @ IFSR
    mrceq   p15, 0, r7, c6, c0, 2           @ IFAR
    cmp     r1, #EXIT_DATA
    mrceq   p15, 0, r6, c5, c0, 0           @ DFSR
    mrceq   p15, 0, r7, c6, c0, 0           @ DFAR
    stm     r3!, {r6, r7}                   @ fsr, far
    vldmia  r4, {d0-d7}
    add     r2, r4, #FRAME_D16
    vldmia  r2, {d16-d31}
    vstmia  r3!, {d0-d15}
    vstmia  r3, {d16-d31}
    add     sp, r4, #FRAME_SIZE
    cps     #MODE_SVC
    ldr     sp, [r5, #SLOT_SP]
    ldr     r2, [r5, #SLOT_CPSR]
    mov     r0, r1
    vpop    {d8-d15}
    pop     {r4-r12, lr}
    msr     cpsr_cx, r2                     @ the kernel's mode and masks, as it called
    bx      lr
.size __exynos_user_exit, . - __exynos_user_exit

.popsection

@ A slot per core: SLOT_*.
.pushsection .bss.exynos_user_slots, "aw", %nobits
.p2align 4
.global __exynos_user_slots
__exynos_user_slots:
    .space  16 * 4
.popsection

@ The CPSR the bootloader started the image in, stored by _start after .bss is zeroed.
.pushsection .bss.exynos_entry_cpsr, "aw", %nobits
.p2align 2
.global __exynos_entry_cpsr
__exynos_entry_cpsr:
    .space 4
.popsection
