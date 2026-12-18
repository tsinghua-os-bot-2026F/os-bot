/* SG2002 I422 -> planar RGB. One 32-bit lane per pair of adjacent pixels.
 * a0..a5 = Y,U,V,R,G,B. a6 = pairs remaining. All planes are packed.
 * Full-range BT.601, identical arithmetic shifts to the Rust reference.
 */
.text
.balign 4
.global akars_i422_rgb
.hidden akars_i422_rgb
.type akars_i422_rgb,@function
akars_i422_rgb:
    beqz a6, 2f
    li t1, 128
    li t2, 2
    li t3, 255
    li t4, 91881
    li t5, 22554
    li t6, 46802
    li a7, 116130
1:
    th.vsetvli t0,a6,e32,m4,d1
    th.vlbu.v v0,(a1)
    th.vlbu.v v4,(a2)
    th.vsub.vx v0,v0,t1
    th.vsub.vx v4,v4,t1
    th.vmul.vx v8,v4,t4
    th.vmul.vx v12,v0,t5
    th.vmul.vx v16,v0,a7
    th.vmul.vx v4,v4,t6
    th.vadd.vv v12,v12,v4
    th.vsra.vi v8,v8,16
    th.vsra.vi v12,v12,16
    th.vsra.vi v16,v16,16
    /* Reuse chroma terms for even and odd pixels. */
    .rept 2
    th.vlsbu.v v20,(a0),t2
    th.vadd.vv v0,v20,v8
    th.vsub.vv v4,v20,v12
    th.vadd.vv v24,v20,v16
    th.vmax.vx v0,v0,zero
    th.vmax.vx v4,v4,zero
    th.vmax.vx v24,v24,zero
    th.vmin.vx v0,v0,t3
    th.vmin.vx v4,v4,t3
    th.vmin.vx v24,v24,t3
    th.vssb.v v0,(a3),t2
    th.vssb.v v4,(a4),t2
    th.vssb.v v24,(a5),t2
    addi a0,a0,1
    addi a3,a3,1
    addi a4,a4,1
    addi a5,a5,1
    .endr
    add a1,a1,t0
    add a2,a2,t0
    sub a6,a6,t0
    slli t0,t0,1
    addi t0,t0,-2
    add a0,a0,t0
    add a3,a3,t0
    add a4,a4,t0
    add a5,a5,t0
    bnez a6,1b
2:
    ret
.size akars_i422_rgb,.-akars_i422_rgb
.section .note.GNU-stack,"",@progbits
