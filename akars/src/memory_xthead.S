/* SG2002 C906 / XTheadVector 0.7.1, LP64D ABI. No calls, allocations or
 * floating-point state. AVL is the remaining byte count, including tails.
 * The two string operations never load across a 64-byte aligned boundary
 * until all bytes in the previous chunk are known to be nonzero.
 */
.text
.macro entry name
    .balign 4
    .global \name
    .type \name,@function
\name:
.endm
.macro endfn name
    .size \name,.-\name
.endm

entry memcpy
    beqz a2,2f
    mv a3,a0
1:
    th.vsetvli t0,a2,e8,m4,d1
    th.vlb.v v4,(a1)
    th.vsb.v v4,(a3)
    sub a2,a2,t0
    add a1,a1,t0
    add a3,a3,t0
    bnez a2,1b
2:
    ret
endfn memcpy

entry memmove
    beqz a2,2f
    beq a0,a1,2f
    sub t1,a0,a1
    /* Unsigned wrap when dst < src selects the safe forward copy too. */
    bgeu t1,a2,3f
    add a3,a0,a2
    add a1,a1,a2
1:
    th.vsetvli t0,a2,e8,m4,d1
    sub a1,a1,t0
    sub a3,a3,t0
    th.vlb.v v4,(a1)
    th.vsb.v v4,(a3)
    sub a2,a2,t0
    bnez a2,1b
2:
    ret
3:
    j memcpy
endfn memmove

entry memset
    beqz a2,2f
    mv a3,a0
1:
    th.vsetvli t0,a2,e8,m4,d1
    th.vmv.v.x v4,a1
    th.vsb.v v4,(a3)
    sub a2,a2,t0
    add a3,a3,t0
    bnez a2,1b
2:
    ret
endfn memset

entry memcmp
    beqz a2,2f
1:
    th.vsetvli t0,a2,e8,m4,d1
    th.vlb.v v4,(a0)
    th.vlb.v v8,(a1)
    th.vmsne.vv v0,v4,v8
    th.vmfirst.m t1,v0
    bgez t1,3f
    sub a2,a2,t0
    add a0,a0,t0
    add a1,a1,t0
    bnez a2,1b
2:
    li a0,0
    ret
3:
    add a0,a0,t1
    add a1,a1,t1
    lbu a0,0(a0)
    lbu a1,0(a1)
    sub a0,a0,a1
    ret
endfn memcmp

entry strlen
    mv a1,a0
    li t2,64
1:
    andi t0,a1,63
    sub t0,t2,t0
    th.vsetvli t0,t0,e8,m4,d1
    th.vlb.v v4,(a1)
    th.vmseq.vi v0,v4,0
    th.vmfirst.m t1,v0
    bgez t1,2f
    add a1,a1,t0
    j 1b
2:
    sub a1,a1,a0
    add a0,a1,t1
    ret
endfn strlen

entry strcmp
    li t2,64
1:
    andi t0,a0,63
    andi t1,a1,63
    bgeu t0,t1,2f
    mv t0,t1
2:
    sub t0,t2,t0
    th.vsetvli t0,t0,e8,m4,d1
    th.vlb.v v4,(a0)
    th.vlb.v v8,(a1)
    th.vmsne.vv v0,v4,v8
    th.vmseq.vi v12,v4,0
    th.vmor.mm v0,v0,v12
    th.vmfirst.m t1,v0
    bgez t1,3f
    add a0,a0,t0
    add a1,a1,t0
    j 1b
3:
    add a0,a0,t1
    add a1,a1,t1
    lbu a0,0(a0)
    lbu a1,0(a1)
    sub a0,a0,a1
    ret
endfn strcmp
.section .note.GNU-stack,"",@progbits
