#if TRIAL_PRINTF
// Trial: one printf and one scanf instead of four and two.
#include <errno.h>
#include <reent.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct __siov { const void *iov_base; size_t iov_len; };
struct __suio { struct __siov *uio_iov; int uio_iovcnt; size_t uio_resid; };
int __sfvwrite_r(struct _reent *, FILE *, struct __suio *);

int __sprint_r(struct _reent *ptr, FILE *fp, struct __suio *uio) {
    int err = 0;
    if (uio->uio_resid != 0) err = __sfvwrite_r(ptr, fp, uio);
    uio->uio_resid = 0;
    uio->uio_iovcnt = 0;
    return err;
}

const uint8_t __action_table[108] = {
    0, 1, 0, 3, 4, 0, 0, 0, 0, 0, 1, 0,
    3, 4, 0, 0, 0, 0, 0, 0, 7, 3, 4, 0,
    0, 0, 0, 0, 0, 0, 3, 4, 0, 0, 0, 0,
    0, 0, 0, 0, 4, 0, 0, 0, 0, 0, 2, 0,
    3, 4, 0, 0, 0, 0, 0, 1, 0, 5, 6, 5,
    0, 0, 0, 0, 1, 0, 5, 6, 0, 0, 0, 0,
    0, 0, 0, 3, 4, 0, 0, 0, 0, 0, 0, 8,
    0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
};
const uint8_t __state_table[108] = {
    1, 2, 11, 4, 11, 5, 6, 1, 11, 1, 2, 11,
    4, 11, 5, 6, 1, 11, 11, 11, 3, 4, 11, 5,
    11, 11, 11, 11, 11, 11, 4, 11, 5, 11, 11, 11,
    11, 11, 11, 11, 11, 11, 11, 11, 11, 5, 8, 11,
    4, 11, 11, 7, 11, 11, 11, 9, 11, 4, 11, 5,
    11, 11, 11, 11, 10, 11, 4, 11, 11, 11, 11, 11,
    11, 11, 11, 4, 11, 11, 11, 11, 11, 11, 11, 3,
    11, 11, 11, 11, 11, 11, 11, 11, 8, 11, 11, 11,
    11, 11, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0,
};
const uint8_t __chclass[256] = {
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    7, 8, 8, 7, 2, 8, 8, 7, 8, 8, 6, 7, 8, 7, 5, 8,
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 8, 8, 8, 8, 8, 8,
    8, 4, 8, 4, 4, 4, 4, 4, 8, 8, 8, 8, 3, 8, 8, 4,
    8, 8, 8, 4, 8, 4, 8, 8, 4, 8, 8, 8, 8, 8, 8, 8,
    8, 4, 8, 4, 4, 4, 4, 4, 3, 4, 3, 8, 3, 8, 4, 4,
    4, 3, 8, 4, 3, 4, 8, 8, 4, 8, 3, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
};

#if TRIAL_PRINTF > 1
int _svfprintf_r(struct _reent *ptr, FILE *fp, const char *format, va_list ap) {
    if ((fp->_flags & __SMBF) && fp->_bf._base == NULL) {
        fp->_bf._base = fp->_p = _malloc_r(ptr, 64);
        if (fp->_p == NULL) {
            ptr->_errno = ENOMEM;
            return EOF;
        }
        fp->_bf._size = 64;
        fp->_w = 64;
    }
    return _vfprintf_r(ptr, fp, format, ap);
}
int _svfiprintf_r(struct _reent *ptr, FILE *fp, const char *format, va_list ap) {
    return _svfprintf_r(ptr, fp, format, ap);
}
#endif

#if TRIAL_SCANF
int __submore(struct _reent *, FILE *);
int __ssvfscanf_r(struct _reent *, FILE *, const char *, va_list);
int __ssrefill_r(struct _reent *ptr, FILE *fp) {
    if (fp->_ub._base != NULL) {
        if (fp->_ub._base != fp->_ubuf) _free_r(ptr, fp->_ub._base);
        fp->_ub._base = NULL;
        if ((fp->_r = fp->_ur) != 0) {
            fp->_p = fp->_up;
            return 0;
        }
    }
    fp->_p = fp->_bf._base;
    fp->_r = 0;
    fp->_flags |= __SEOF;
    return EOF;
}
int _sungetc_r(struct _reent *ptr, int c, FILE *fp) {
    if (c == EOF) return EOF;
    fp->_flags &= ~__SEOF;
    c = (unsigned char)c;
    if (fp->_ub._base != NULL) {
        if (fp->_r >= fp->_ub._size && __submore(ptr, fp)) return EOF;
        *--fp->_p = c;
        fp->_r++;
        return c;
    }
    if (fp->_bf._base != NULL && fp->_p > fp->_bf._base && fp->_p[-1] == c) {
        fp->_p--;
        fp->_r++;
        return c;
    }
    fp->_ur = fp->_r;
    fp->_up = fp->_p;
    fp->_ub._base = fp->_ubuf;
    fp->_ub._size = sizeof(fp->_ubuf);
    fp->_ubuf[sizeof(fp->_ubuf) - 1] = c;
    fp->_p = &fp->_ubuf[sizeof(fp->_ubuf) - 1];
    fp->_r = 1;
    return c;
}
size_t _sfread_r(struct _reent *ptr, void *buf, size_t size, size_t count, FILE *fp) {
    size_t resid = count * size, total = resid;
    char *p = buf;
    if (resid == 0) return 0;
    while (resid > (size_t)fp->_r) {
        size_t r = fp->_r;
        memcpy(p, fp->_p, r);
        fp->_p += r;
        fp->_r = 0;
        p += r;
        resid -= r;
        if (__ssrefill_r(ptr, fp)) return (total - resid) / size;
    }
    memcpy(p, fp->_p, resid);
    fp->_r -= resid;
    fp->_p += resid;
    return count;
}
int __ssvfiscanf_r(struct _reent *ptr, FILE *fp, const char *format, va_list ap) {
    return __ssvfscanf_r(ptr, fp, format, ap);
}
#endif
#endif
