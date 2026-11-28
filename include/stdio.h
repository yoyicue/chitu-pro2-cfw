/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Minimal bare-metal stdio.h for SDK headers (printf/puts provided by system.a).
 */
#ifndef _CHITU_STDIO_H_
#define _CHITU_STDIO_H_

#include <stddef.h>
#include <stdarg.h>

int putchar(int c);
int puts(const char *s);
int printf(const char *fmt, ...);
int sprintf(char *out, const char *fmt, ...);
int snprintf(char *buf, unsigned long size, const char *fmt, ...);

#endif /* _CHITU_STDIO_H_ */
