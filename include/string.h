/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Minimal bare-metal string.h backed by BR23 MaskROM stubs (0x021127a4..c8).
 */
#ifndef _CHITU_STRING_H_
#define _CHITU_STRING_H_

#include <stddef.h>

void  *memcpy(void *dst, const void *src, size_t n);
void  *memmove(void *dst, const void *src, size_t n);
void  *memset(void *s, int c, size_t n);
int    memcmp(const void *s1, const void *s2, size_t n);
void  *memmem(const void *haystack, size_t haystacklen,
              const void *needle, size_t needlelen);
size_t strlen(const char *s);
int    strcmp(const char *s1, const char *s2);
int    strncmp(const char *s1, const char *s2, size_t n);
char  *strcpy(char *dst, const char *src);
char  *strstr(const char *haystack, const char *needle);

#endif /* _CHITU_STRING_H_ */
