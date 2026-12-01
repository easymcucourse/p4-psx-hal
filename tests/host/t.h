/* SPDX-License-Identifier: MPL-2.0
 * Tiny assertion helpers for the host unit tests. */
#pragma once
#include <stdio.h>
#include <stdlib.h>
static int t_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); t_fail++; } } while (0)
#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { printf("FAIL %s:%d: %s == %s (%lld != %lld)\n", __FILE__, __LINE__, #a, #b, _a, _b); t_fail++; } } while (0)
#define DONE() do { printf("%s: %s\n", __FILE__, t_fail ? "FAILED" : "ok"); return t_fail ? 1 : 0; } while (0)
