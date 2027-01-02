/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef XHCI_CLOCK_H
#define XHCI_CLOCK_H

/*
 * The driver's microsecond clock, a u32 that wraps.
 *
 * On a Raspberry Pi it is the system timer (timing.h's get_time()), a single
 * read at a fixed address. Elsewhere there is nothing at that address and the
 * value would never change, so the E clock of timer.device takes its place.
 * XHCIDevice.timerBase says which: NULL for the Pi's (xhci_open_libraries()).
 * It is passed along rather than kept in a global, as the driver is ROM-able.
 *
 * Both can be read from interrupt code.
 */

#include <exec/types.h>
#include <devices/timer.h>
#ifdef __INTELLISENSE__
#include <clib/timer_protos.h>
#else
#include <proto/timer.h>
#endif

#include <timing.h>
#include <types.h>

static inline u32 xhci_clock_us(struct Device *TimerBase)
{
	if (TimerBase == NULL)
		return get_time();

	struct EClockVal ticks;
	u32 rate = ReadEClock(&ticks);
	u32 rest = ticks.ev_hi, seconds = ticks.ev_lo, high, low;

	/* seconds * 1000000 + rest * 1000000 / rate, with the 64-bit products and
	 * dividends in register pairs: exact, so it wraps like a 32-bit counter. */
	asm("divu.l %2,%0:%1" : "+d"(rest), "+d"(seconds) : "d"(rate) : "cc");
	low = rest;
	asm("mulu.l %2,%0:%1" : "=&d"(high), "+d"(low) : "d"(1000000UL) : "cc");
	asm("divu.l %2,%0:%1" : "+d"(high), "+d"(low) : "d"(rate) : "cc");
	return seconds * 1000000UL + low;
}

#endif
