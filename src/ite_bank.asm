;--------------------------------------------------------------------------
; ite_bank.asm — IT5570E hardware bank-switching trampolines & mirror header
;
; Verified directly against stock ec_fw.bin (L51_SWITCH @ 0x2a00..0x2a9f):
;   Bank window: 0x8000..0xFFFF selects 32 KiB flash bank via SFR P1[2:0]
;     - Common (0x0000..0x7FFF): always mapped to flash 0x00000..0x07FFF
;     - BANK0  (linker 0x18000): P1[2:0] = 001 (1) -> flash 0x08000..0x0FFFF
;     - BANK1  (linker 0x28000): P1[2:0] = 010 (2) -> flash 0x10000..0x17FFF
;     - BANK2  (linker 0x38000): P1[2:0] = 011 (3) -> flash 0x18000..0x1FFFF
;
; Stock Keil L51_SWITCH sequence (0x2a00, 0x2a14, 0x2a28):
;   PUSH 0x08; MOV A,#0x2a; PUSH ACC; PUSH DPL; PUSH DPH;
;   MOV 0x08,#<ret_off>; SETB/CLR P1.0, P1.1, P1.2; RET
;
; SDCC 4.6.0 MCS-51 banked ABI:
;   - __sdcc_banked_call: target LSB in R0, MSB in R1, bank byte in R2
;     (R2[2:0] matches P1[2:0] = 1/2/3 directly via linker -Wl-b addresses)
;   - __sdcc_banked_ret : restores caller bank from stack and returns
;   - __sdcc_banked_jump: switches bank and jumps without saving caller bank
;   - Preserves A, B, DPTR, PSW (incl. CY), and P1[7:3]; atomic around P1 RMW.
;--------------------------------------------------------------------------

	.module ite_bank

_P1	= 0x90
_IE	= 0xa8
_EA	= 0xaf

;--------------------------------------------------------------------------
; ITE hardware mirror signature header at absolute address 0x0040..0x006F
; (48 bytes, exact match to stock ec_fw.bin).
;--------------------------------------------------------------------------
	.area ITEHDR (ABS,CODE)
	.org 0x0040
	.db 0xa5, 0xa5, 0xa5, 0xa5, 0xa5, 0xa5, 0xa5, 0x95
	.db 0x85, 0x12, 0x5a, 0x5a, 0xaa, 0x7e, 0x55, 0x55
	.ascii "ITE EC-V00.1   "
	.db 0x00
	.ascii "ITE 128K       "
	.db 0x00

;--------------------------------------------------------------------------
; Software bank shadow in DSEG (initialized to BANK0 = 1 in GSINIT after
; __mcs51_genRAMCLEAR so __sdcc_banked_call never reads P1 pins via PUSH _P1).
;--------------------------------------------------------------------------
	.area DSEG (DATA)
	.globl _g_ite_cur_bank
_g_ite_cur_bank::
	.ds 1

	.area GSINIT (CODE)
	mov	_g_ite_cur_bank, #0x01

;--------------------------------------------------------------------------
; Unbanked common-area bank-switching trampolines.
; Placed in CSEG (not HOME) so HOME holds only __interrupt_vect (0x0000..0x002D)
; and never collides with ITEHDR at 0x0040..0x006F.
;--------------------------------------------------------------------------
	.area CSEG (CODE)

	.globl __sdcc_banked_call
	.globl __sdcc_banked_ret
	.globl __sdcc_banked_jump
	.globl sdcc_atomic_exchange_rollback_start
	.globl sdcc_atomic_exchange_rollback_end

; Empty restartable-atomic range (compiled with --norestartseqatomics so
; __interrupt_vect stays inside 0x0000..0x003F without hitting ITEHDR).
sdcc_atomic_exchange_rollback_start::
sdcc_atomic_exchange_rollback_end::

__sdcc_banked_call::
	push	_g_ite_cur_bank	; save caller bank from IRAM shadow (avoid P1 pin read)
	xch	a, r0		; save Acc in r0 (register-bank independent)
	push	acc		; push target LSB
	mov	a, r1
	push	acc		; push target MSB
	mov	a, r2		; target bank byte (1=BANK0, 2=BANK1, 3=BANK2)
	anl	a, #0x07	; isolate IT5570 bank-select bits P1[2:0]
	push	_IE		; save IE without modifying PSW/CY
	clr	_EA		; atomic update of shadow + P1[2:0]
	mov	_g_ite_cur_bank, a
	anl	_P1, #0xf8	; RMW P1 output latch: preserve P1[7:3]
	orl	_P1, a		; select target bank
	pop	_IE		; restore interrupt enable state
	xch	a, r0		; restore Acc
	ret			; jump to target (MSB:LSB popped from stack)

__sdcc_banked_ret::
	xch	a, r0		; save Acc (e.g. byte 3 of 32-bit return value)
	pop	acc		; pop saved caller bank byte
	anl	a, #0x07	; isolate saved P1[2:0]
	push	_IE		; save IE without modifying PSW/CY
	clr	_EA		; atomic update of shadow + P1[2:0]
	mov	_g_ite_cur_bank, a
	anl	_P1, #0xf8	; RMW P1 output latch: preserve P1[7:3]
	orl	_P1, a		; restore caller bank
	pop	_IE		; restore interrupt enable state
	xch	a, r0		; restore Acc
	ret			; return to caller

__sdcc_banked_jump::
	xch	a, r0		; save Acc in r0
	push	acc		; push target LSB
	mov	a, r1
	push	acc		; push target MSB
	mov	a, r2		; target bank byte (1=BANK0, 2=BANK1, 3=BANK2)
	anl	a, #0x07	; isolate IT5570 bank-select bits P1[2:0]
	push	_IE		; save IE without modifying PSW/CY
	clr	_EA		; atomic update of shadow + P1[2:0]
	mov	_g_ite_cur_bank, a
	anl	_P1, #0xf8	; RMW P1 output latch: preserve P1[7:3]
	orl	_P1, a		; switch bank without saving return bank
	pop	_IE		; restore interrupt enable state
	xch	a, r0		; restore Acc
	ret			; jump to target
