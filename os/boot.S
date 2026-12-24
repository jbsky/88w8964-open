/* boot.S - vectors, reset, stacks and faults of the 88W8964, written for this firmware (stock 0x0-0x5B4 and 0xD480B65C do the same work).
 * What needs no assembler is in os/boot_c.c.  The body runs from DDR: the boot loader has loaded it before the reset vector is taken. */
	.syntax unified
	.arch armv7-a
	.arm

/* ---- in place at 0: the eight vectors, each through its word behind them */
	.section .named.0x0, "ax", %progbits
	.rept 8
	ldr pc, [pc, #24]
	.endr
	.word os_reset
	.word os_fault_undef
	.word os_fault_svc
	.word os_fault_prefetch
	.word os_fault_data
	.word os_fault_reserved
	.word 0xFFFF1C00                @ IRQ: the ROM saves the context, then calls *(0x7F660)
	.word os_mac_irq

/* ---- reset, both cores */
	.section .text.os_reset, "ax", %progbits
	.global os_reset
	.type os_reset, %function
os_reset:
	bl os_dcache_drop
	mov r8, #0
	mcr p15, 0, r8, c7, c5, 6       @ branch predictor
	mrc p15, 0, r9, c1, c0, 0       @ SCTLR: vectors at 0, no prediction, no caches, no MMU
	movw r7, #0x3805
	bic r9, r9, r7
	mcr p15, 0, r9, c1, c0, 0
	mcr p15, 0, r8, c8, c7, 0       @ TLB
	dsb
	mrc p15, 0, r5, c0, c0, 5
	ands r5, r5, #3
	bne second

	ldr r4, =0x7F590                @ the variables of the ROM kernel
	mov r6, #0x80000
	bl zero
	ldr r4, =0x7F600
	ldr r6, =os_lowlevel_init
	ldr r7, =os_app_define
	ldr r8, =os_irq_resume
	add r9, r4, #0x58
	stmia r9, {r6, r7, r8}          @ 0x7F658: what the ROM kernel calls at start, then to define the tasks, then after an IRQ
	ldr r6, =0xF0F0F0F0
	str r6, [r4]                    @ 0x7F600: "the kernel is starting"
	ldr sp, =0x56EE0
	ldr r4, =0x8000200C
	mvn r6, #0
	str r6, [r4]
	ldr r4, =0x7F108
	mov r6, #0
	str r6, [r4]
	dsb
	sev
	mov r0, #0
	bl os_boot_core
	ldr r4, =0x565C8                @ the zeroed variables, stacks included: nothing is on this one
	ldr r6, =0x7D2CC
	bl zero
	ldr lr, =halt
	ldr pc, =0xFFFF2BC5             @ the ROM kernel (Thumb) never returns
halt:	b halt

/* the other core waits for the word os_app_define writes at 0x44954 */
second:
	wfe
	ldr r4, =0x44954
	ldr r6, =0x31323334
1:	ldr r7, [r4]
	teq r7, r6
	bne 1b
	adr r0, stacks1
	bl set_stacks
	ldr sp, [r0]
	mov r0, r5
	bl os_boot_core
	ldr pc, =0xFFFF5B08             @ joins the ROM scheduler

/* words [r4, r6) = 0; r7 lost */
zero:
	mov r7, #0
2:	str r7, [r4], #4
	cmp r4, r6
	blo 2b
	bx lr

/* ---- the call the ROM makes before the tasks exist: stacks of core 0, the system stack and the first free address */
	.global os_lowlevel_init
	.type os_lowlevel_init, %function
os_lowlevel_init:
	mov r12, lr
	adr r0, stacks0
	bl set_stacks
	ldr r3, [r0]                    @ kept for the kernel; the caller's own stack stays
	ldr r1, =0x7F5C0
	ldr r2, =0x7D2D0
	str r3, [r1, #4]
	str r2, [r1]
	bx r12

/* r0 -> the stack tops for abort, undefined, FIQ and IRQ mode; leaves in supervisor mode, IRQ masked, r0 on the word behind them */
set_stacks:
	msr cpsr_c, #0x97
	ldr sp, [r0], #4
	msr cpsr_c, #0x9B
	ldr sp, [r0], #4
	msr cpsr_c, #0x91
	ldr sp, [r0], #4
	mov r11, #0
	mov r10, #0
	msr cpsr_c, #0x92
	ldr sp, [r0], #4
	msr cpsr_c, #0x93
	bx lr
stacks0: .word 0xD4810B68, 0xD4810BE8, 0x572E0, 0x56AE0, 0x56EE0
stacks1: .word 0xD4810C68, 0xD4810CE8, 0x57EE0, 0x576E0, 0x57AE0

/* ---- after the ROM has saved the context of an IRQ */
	.global os_irq_resume
	.type os_irq_resume, %function
os_irq_resume:
	bl os_irq_body
	ldr pc, =0xFFFF1C78
	.ltorg

/* ---- D-cache dropped by set and way, every level that has one; no stack yet.  r0-r4, r6-r10, r12 lost */
	.section .text.os_dcache_drop, "ax", %progbits
	.global os_dcache_drop
	.type os_dcache_drop, %function
os_dcache_drop:
	mov r12, #0
	mcr p15, 0, r12, c7, c5, 0      @ I-cache
	mrc p15, 1, r10, c0, c0, 1      @ CLIDR: 3 bits per level, bits 24-26 = levels to handle
	ubfx r9, r10, #24, #3
3:	subs r9, r9, #1
	bxmi lr
	and r0, r10, #7
	lsr r10, r10, #3
	cmp r0, #2                      @ no data cache at this level
	blt 6f
	mcr p15, 2, r12, c0, c0, 0      @ CSSELR = level << 1
	isb
	mrc p15, 1, r1, c0, c0, 0       @ CCSIDR
	ubfx r2, r1, #0, #3
	add r2, r2, #4                  @ log2 of the line
	ubfx r3, r1, #3, #10            @ last way
	ubfx r4, r1, #13, #15           @ last set
	clz r6, r3                      @ shift of the way field
4:	lsl r7, r4, r2
	orr r7, r7, r12
	mov r8, r3
5:	orr r0, r7, r8, lsl r6
	mcr p15, 0, r0, c7, c6, 2
	subs r8, r8, #1
	bpl 5b
	subs r4, r4, #1
	bpl 4b
6:	add r12, r12, #2
	b 3b

/* ---- faults: a dump at 0xC0000150 for the host (code, address, instruction, r0-r15, CPSR, SPSR), then the command pump alone */
	.section .text.os_fault, "ax", %progbits
	.macro fault name, code
	.global \name
	.type \name, %function
\name:	stmdb sp, {r0-r2}               @ below the stack pointer, which stays
	mov r1, #\code
	b dump
	.endm
	fault os_fault_undef, 0x21
	fault os_fault_svc, 0x22
	fault os_fault_prefetch, 0x23
	fault os_fault_data, 0x24
	fault os_fault_reserved, 0x25
dump:
	mov r0, #0xC0000000
	add r0, r0, #0x150
	stmia r0, {r1, lr}
	ldr r1, [lr]
	mrs r2, spsr
	str r1, [r0, #8]
	str r2, [r0, #0x50]
	orr r2, r2, #0xC0
	mov r1, sp
	msr cpsr_c, r2                  @ the mode that failed, for its sp and lr
	str sp, [r0, #0x54]
	ldr sp, =0xD4810BE8
	ldmdb r1, {r0-r2}

/* also called by the C to give up: the registers saved, then the command pump, never back */
	.global os_give_up
	.type os_give_up, %function
os_give_up:
	stmdb sp, {r0, r1}
	mrs r0, cpsr
	cpsid if
	ldr r1, =0xC0000168
	str r0, [r1, #0x34]             @ +0x9C: CPSR
	stmia r1, {r2-r12}
	str sp, [r1, #0x2C]
	str lr, [r1, #0x30]
	ldmdb sp, {r2, r3}
	stmdb r1, {r2, r3}              @ +0x60, +0x64: r0, r1
	mov r0, #0
	b os_cmd_pump
	.ltorg
