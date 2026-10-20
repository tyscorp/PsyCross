#ifndef STRINGS_H
#define STRINGS_H

/* This directory is on the include path of every PsyCross user, so this
 * file is found for <strings.h> before the system header. GCC and clang
 * forward to the system header, which declares strcasecmp and
 * strncasecmp; other compilers have no <strings.h> and get the string
 * and ctype declarations instead. */
#ifdef __GNUC__
#include_next <strings.h>
#else
#include <string.h>
#include <ctype.h>
#endif

#endif
