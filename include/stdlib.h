/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Minimal bare-metal stdlib.h for SDK headers (malloc/free provided by system.a).
 */
#ifndef _CHITU_STDLIB_H_
#define _CHITU_STDLIB_H_

#include <stddef.h>

void *malloc(size_t size);
void *zalloc(size_t size);
void *calloc(size_t nmemb, size_t size);
void *realloc(void *ptr, size_t size);
void  free(void *ptr);

#endif /* _CHITU_STDLIB_H_ */
