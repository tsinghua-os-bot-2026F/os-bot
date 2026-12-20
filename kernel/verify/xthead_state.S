/* C906 user probe. No C calls between setting and checking v0..v31.
 * a0=input, a1=output, a2=tag, a3=pid (zero selects sched_yield).
 */
.text
.global check_live_vector
.type check_live_vector,@function
check_live_vector:
    mv t0,a0
    mv t1,a1
    th.vsetvli t2,zero,e8,m8,d1
    li t3,128
    bne t2,t3,4f
    .irp r,0,8,16,24
    th.vlb.v v\r,(t0)
    add t0,t0,t2
    .endr
    andi t3,a2,3
    andi t4,a2,1
    csrw vxrm,t3
    csrw vxsat,t4
    andi t5,a2,7
    addi t5,t5,5
    th.vsetvli t6,t5,e32,m4,d1
    csrr t0,vtype
    li a7,124
    beqz a3,1f
    mv a0,a3
    li a1,10
    li a7,129
1:
    li a4,3
    csrw vstart,a4
    ecall
    bnez a0,4f
    csrr a5,vstart
    csrw vstart,zero
    bne a4,a5,4f
    csrr a5,vl
    bne a5,t5,4f
    csrr a5,vtype
    bne a5,t0,4f
    csrr a5,vxrm
    bne a5,t3,4f
    csrr a5,vxsat
    bne a5,t4,4f
    th.vsetvli t2,zero,e8,m8,d1
    .irp r,0,8,16,24
    th.vsb.v v\r,(t1)
    add t1,t1,t2
    .endr
    li a0,0
    ret
4:
    csrw vstart,zero
    li a0,1
    ret
.size check_live_vector,.-check_live_vector
.section .note.GNU-stack,"",@progbits
