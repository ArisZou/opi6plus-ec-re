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

;--------------------------------------------------------------------------
; IT5570E-safe CRT0 overrides (linked before mcs51.lib):
;   - __mcs51_genXINIT    : pure DPTR-only CODE->XDATA copy (zero P2 /
;                           MOVX @R0/@R1). Skipped immediately when XINIT==0
;                           (enforced for main firmware by tools/ihx2ecbin.py),
;                           while still supporting standalone unit harnesses.
;   - __mcs51_genRAMCLEAR : zeroes 8051 IRAM 0xFF..0x01 (leaves R0=0).
;   - __mcs51_genXRAMCLEAR: DPTR-only XSEG zero loop (no PSEG / P2 / @Ri).
;--------------------------------------------------------------------------
	.area GSINIT3 (CODE)
	.globl __mcs51_genXINIT
__mcs51_genXINIT::
	mov	r1, #l_XINIT
	mov	a, r1
	orl	a, #(l_XINIT >> 8)
	jz	00003$
	mov	r2, #((l_XINIT + 255) >> 8)
	mov	r3, #s_XINIT
	mov	r4, #(s_XINIT >> 8)
	mov	r5, #s_XISEG
	mov	r6, #(s_XISEG >> 8)
00001$:	mov	dpl, r3
	mov	dph, r4
	clr	a
	movc	a, @a+dptr
	inc	dptr
	mov	r3, dpl
	mov	r4, dph
	mov	dpl, r5
	mov	dph, r6
	movx	@dptr, a
	inc	dptr
	mov	r5, dpl
	mov	r6, dph
	djnz	r1, 00001$
	djnz	r2, 00001$
00003$:

	.area GSINIT4 (CODE)
	.globl __mcs51_genRAMCLEAR
	.globl __mcs51_genXRAMCLEAR
__mcs51_genRAMCLEAR::
	clr	a
	mov	r0, #0xff
00004$:	mov	@r0, a
	djnz	r0, 00004$

__mcs51_genXRAMCLEAR::
	mov	r0, #l_XSEG
	mov	a, r0
	orl	a, #(l_XSEG >> 8)
	jz	00008$
	mov	r1, #((l_XSEG + 255) >> 8)
	mov	dptr, #s_XSEG
	clr	a
00007$:	movx	@dptr, a
	inc	dptr
	djnz	r0, 00007$
	djnz	r1, 00007$
00008$:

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
