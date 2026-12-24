/* stubs.S - what the open code still calls or stores by a fixed address, placed there by graft.py ("place" of tools/steps.json).
 * Most of these hooks do nothing (they are empty in the stock too): r0 goes through.  The others jump to the open function. */
	.syntax unified
	.arch armv7-a
	.arm

	.macro at addr
	.section .named.\addr, "ax", %progbits
	.endm
	.macro empty addr
	at \addr
	bx lr
	.endm
	.macro jump addr, to
	at \addr
	ldr pc, [pc, #-4]
	.word \to
	.endm

	empty 0xF300                    @ os_chan_switch
	empty 0x20F1C                   @ os_bss_start: five hooks and 0x43F80
	empty 0x20F3C
	empty 0x20F4C                   @ os_irq_dispatch: three hooks, 0x20F98 and 0xD4808308
	at 0x20F64                      @ os_bss_start, then the command task: one return for both
	nop
	bx lr
	empty 0x20F70
	at 0x20F8C                      @ os_irq_dispatch, os_cmd_task, os_bss_start, os_irq_dispatch: one return for the four
	nop
	nop
	nop
	bx lr
	at 0x20FB0                      @ os_stats_tick, os_bss_start
	nop
	bx lr
	empty 0x20FCC                   @ os_cmd_task
	empty 0x210A4                   @ os_sys_irq
	at 0x28B50                      @ os_rx_task, twice
	nop
	bx lr
	empty 0x4341C                   @ the host command 0x1182
	empty 0x43F80                   @ the parameters of the BSS, told to nobody
	empty 0x44080
	empty 0x440B0                   @ os_clk_gate
	empty 0x44310                   @ the lists: before and after a change
	empty 0x44318
	empty 0xD4805674                @ posted by the host command 0x1176
	empty 0xD48082FC
	empty 0xD4808308
	empty 0xD4808344
	empty 0xD480A3A8

	at 0x1D3BC                      @ the five hooks os_radio_hooks_cal stores: one return
	nop
	nop
	nop
	nop
	bx lr
	at 0x6BC4                       @ two hooks os/boot.c stores: nothing, then "yes"
	bx lr
	mov r0, #1
	bx lr
	at 0x1480                       @ the idle thread (os_app_start)
1:	dsb
	wfi
	b 1b

	jump 0x16C, os_give_up
	jump 0xD480B1D4, os_give_up
	jump 0x248, os_mmu_on
	jump 0x290, os_cache_on
	jump 0x44060, os_spectral_stop
	jump 0x44388, os_spectral_stop
	jump 0xD4808300, os_spectral_stop
	jump 0x44068, 0xD480A6C8
	at 0xD480A6C8                   @ (address, length): zeroed; 12 bytes, too long for the relay's 8
	mov r2, #0
	ldr pc, [pc, #-4]
	.word os_memset_lib
