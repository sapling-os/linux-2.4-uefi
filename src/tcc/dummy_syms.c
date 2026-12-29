/* SPDX-License-Identifier: GPL-2.0-only */
#define DUMMY(x) const char x = 0xcc;

int abs(int a) { return a < 0 ? -a : a; }

/* tcc calls these for 64-bit shifts */
typedef union {
    long long value;
    struct { unsigned lo, hi; } word;
} dword;

long long __ashldi3(long long a, int b)
{
    dword u;
    u.value = a;
    if (b >= 32) {
        u.word.hi = u.word.lo << (b - 32);
        u.word.lo = 0;
    } else if (b) {
        u.word.hi = (u.word.hi << b) | (u.word.lo >> (32 - b));
        u.word.lo <<= b;
    }
    return u.value;
}

long long __lshrdi3(unsigned long long a, int b)
{
    dword u;
    u.value = a;
    if (b >= 32) {
        u.word.lo = u.word.hi >> (b - 32);
        u.word.hi = 0;
    } else if (b) {
        u.word.lo = (u.word.lo >> b) | (u.word.hi << (32 - b));
        u.word.hi >>= b;
    }
    return u.value;
}

long long __ashrdi3(long long a, int b)
{
    return a < 0 ? ~__lshrdi3(~a, b) : __lshrdi3(a, b);
}

void *__builtin_return_address(int a) { return 0; }

DUMMY(__skb_cb_too_small_for_tcp)
DUMMY(cookie_v4_init_sequence)
DUMMY(save_i387_soft)
DUMMY(restore_i387_soft)
DUMMY(__this_fixmap_does_not_exist)
DUMMY(__bad_udelay)
DUMMY(__bad_ndelay)
DUMMY(__br_lock_usage_bug)
DUMMY(__get_user_bad)
DUMMY(__put_user_bad)
DUMMY(__buggy_fxsr_alignment)
DUMMY(__get_user_X)
