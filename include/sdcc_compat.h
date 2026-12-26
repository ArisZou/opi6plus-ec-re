#ifndef SDCC_COMPAT_H
#define SDCC_COMPAT_H

/* Portability layer for SDCC 4.x (mcs51), Keil C51, and host syntax tools. */

#include <stdbool.h>
#include <stdint.h>

#if defined(__SDCC) || defined(SDCC)

#ifndef XDATA
#define XDATA __xdata
#endif
#ifndef CODE
#define CODE __code
#endif
#ifndef DATA
#define DATA __data
#endif
#ifndef IDATA
#define IDATA __idata
#endif
#ifndef PDATA
#define PDATA __pdata
#endif
#ifndef BIT
#define BIT __bit
#endif
#ifndef REENTRANT
#define REENTRANT __reentrant
#endif
#ifndef BANKED
#define BANKED __banked
#endif

#define SFR_AT(name, addr)      __sfr __at(addr) name
#define SBIT_AT(name, addr)     __sbit __at(addr) name
#define INTERRUPT(vec)          __interrupt(vec)
#define USING_BANK(bank)        __using(bank)
#define NOP()                   __asm nop __endasm

#define XDATA_REG(type, addr)   (*(__xdata volatile type *)(addr))
#define XDATA_ARR(type, addr)   ((__xdata volatile type *)(addr))
#define CODE_ARR(type, addr)    ((__code const type *)(addr))

#define XDATA_AT(type, name, addr)          __xdata __at(addr) type name
#define XDATA_ARR_AT(type, name, len, addr) __xdata __at(addr) type name[len]

#elif defined(__C51__) || defined(__CX51__)

#include <intrins.h>

#define __xdata     xdata
#define __code      code
#define __data      data
#define __idata     idata
#define __pdata     pdata
#define __bit       bit
#define __reentrant reentrant

#ifndef XDATA
#define XDATA xdata
#endif
#ifndef CODE
#define CODE code
#endif
#ifndef DATA
#define DATA data
#endif
#ifndef IDATA
#define IDATA idata
#endif
#ifndef PDATA
#define PDATA pdata
#endif
#ifndef BIT
#define BIT bit
#endif
#ifndef REENTRANT
#define REENTRANT reentrant
#endif
#ifndef BANKED
#define BANKED
#endif

#define SFR_AT(name, addr)      sfr name = addr
#define SBIT_AT(name, addr)     sbit name = addr
#define INTERRUPT(vec)          interrupt vec
#define USING_BANK(bank)        using bank
#define NOP()                   _nop_()

#define XDATA_REG(type, addr)   (*(volatile type xdata *)(addr))
#define XDATA_ARR(type, addr)   ((volatile type xdata *)(addr))
#define CODE_ARR(type, addr)    ((const type code *)(addr))

#define XDATA_AT(type, name, addr)          type xdata name _at_ addr
#define XDATA_ARR_AT(type, name, len, addr) type xdata name[len] _at_ addr

#else

/* Host static analysis / editor fallback */
#define __xdata
#define __code
#define __data
#define __idata
#define __pdata
#define __bit       bool
#define __reentrant

#ifndef XDATA
#define XDATA
#endif
#ifndef CODE
#define CODE
#endif
#ifndef DATA
#define DATA
#endif
#ifndef IDATA
#define IDATA
#endif
#ifndef PDATA
#define PDATA
#endif
#ifndef BIT
#define BIT bool
#endif
#ifndef REENTRANT
#define REENTRANT
#endif
#ifndef BANKED
#define BANKED
#endif

#define SFR_AT(name, addr)      extern volatile uint8_t name
#define SBIT_AT(name, addr)     extern volatile bool name
#define INTERRUPT(vec)
#define USING_BANK(bank)
#define NOP()                   ((void)0)

#define XDATA_REG(type, addr)   (*(volatile type *)(uintptr_t)(addr))
#define XDATA_ARR(type, addr)   ((volatile type *)(uintptr_t)(addr))
#define CODE_ARR(type, addr)    ((const type *)(uintptr_t)(addr))

#define XDATA_AT(type, name, addr)          extern type name
#define XDATA_ARR_AT(type, name, len, addr) extern type name[len]

#endif /* compiler selection */

#endif /* SDCC_COMPAT_H */
