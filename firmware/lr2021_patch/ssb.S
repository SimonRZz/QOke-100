; LR2021 PRAM blob "SSB1": polar modulator back end. Plays records from RAM at a cycle-counted
; rate: each record writes the synthesizer word 0xF40144 (base + int16 offset) and the PA code
; 0xF4031C[11:0]. The host streams 128-record chunks with WriteTxFifo (0x0002) while this command
; runs: the SPI block writes the TX FIFO in hardware even while the CPU is busy (lr2021-re
; pram-lora-tx.md). At each chunk boundary the blob copies the FIFO to the play buffer, clears the
; FIFO (ROM ClearTxFifo 0x64BC, rewinds the write pointer) and drops BUSY for 65 updates
; (0xF24004 = 0x80000000, what the ROM main loop writes before it sleeps; 0x02000000 raises it
; again). The host sends the next chunk on BUSY's falling edge. Neither the IRQ line (the Core2021
; board leaves DIO11 unconnected) nor the SPI status bytes (frozen while a command runs) can carry
; the request. Chunk 0 goes out unasked, ~0.3 ms after the play command. Gapless as long as the
; host answers within one chunk (128 updates).
;
; Record (little-endian word): [15:0] int16 frequency offset in word units (Hz * 2^20 / 1e6),
; [27:16] PA code, bit 31 end of transmission.
;
; Carrier watchdog: a chunk that hasn't arrived at a boundary is replaced by silence (offset 0,
; PA code 0); after maxmiss boundaries in a row the command ends and (flags bit 0) calls SetFs,
; which ends any carrier. Same with the end record and with no first chunk within ~1 s.
;
; Entries: 1 hello "SSB1"; 2 play; 3 stats (17 words, BE); 4 probe (FIFO/IRQ registers, BE).
; play params (BE): cyc (4) delay loops per normal update, cycf (4) delay loops for the update at a
;   chunk boundary, maxmiss (2), flags (1: bit 0 SetFs at the end), irqmask (4).
; Assemble with build.sh (GNU as for ARC, no compiler needed). Registers: only r0-r3, r10-r15,
; r26-r31 exist (reduced register file, lr2021-re lr2021-cpu.md).

        .arc_attribute Tag_ARC_ABI_rf16, 1
        .section .text
        .global _start

        .equ FIFO,  0x807C00            ; TX FIFO base while playing (1 KB window)
        .equ PLAY,  0x807A00            ; play buffer, 128 words
        .equ ST,    0x807800            ; statistics
        .equ CHUNK, 128

        .equ S_FLIPS, 0                 ; chunks taken from the host
        .equ S_MISS, 4                  ; boundaries without a complete chunk
        .equ S_MAXRUN, 8                ; longest run of misses
        .equ S_UPD, 12                  ; updates played
        .equ S_SUM, 16                  ; sum of the records played (integrity check)
        .equ S_WHY, 20                  ; 1 end record, 2 no first chunk, 3 watchdog
        .equ S_LVL, 24                  ; 0xF3003C at the last boundary
        .equ S_BASE, 28
        .equ S_PA0, 32
        .equ S_CYC, 36
        .equ S_CYCF, 40
        .equ S_MAXMISS, 44
        .equ S_FLAGS, 48
        .equ S_MASK, 52
        .equ S_RUN, 56
        .equ S_ST32, 60
        .equ S_LVLMAX, 64               ; largest 0xF3003C seen at a boundary
        ; entry 6 (pktrun)
        .equ S_P_REST, 68               ; packets restarted
        .equ S_P_WHY, 72                ; 1 FIFO dry (end of stream), 2 restart limit, 3 restart failed, 4 TX not running
        .equ S_P_STATE, 76              ; radio state byte [gp,11] in TX
        .equ S_P_WAITMAX, 80            ; longest wait for the ROM to leave TX after a packet end (loops)
        .equ S_P_STARTMAX, 84           ; longest wait for the engine to run again after SetTx (loops)
        .equ S_P_LOOPS, 88              ; main loop iterations
        .equ S_P_LVLMIN, 92             ; lowest FIFO level seen while streaming (before the end)
        .equ S_P_ENG, 96                ; 0xF30900 at the start
        .equ S_P_TO, 100                ; SetTx parameters: 3 bytes timeout (copied from the command)
        .equ S_P_DRY, 104
        .equ S_P_MAXREST, 108
        .equ S_P_THR, 112
        .equ S_P_FALLS, 116             ; BUSY high -> low (requests)
        .equ S_P_LVLMAX, 120            ; highest FIFO level after the start
        .equ S_P_BUSYLO, 124            ; current BUSY state (1 low)
        .equ S_P_TRACE, 128             ; 4 x (level at the fall, highest level after it)
        .equ S_P_REGS, 160              ; restarts 1..2: F30838 F30800 F30904 F30014 F30010 F3003C before SetFs, the same after SetTx
        .equ S_P_F0, 256                ; falls at the last restart (the trace restarts there)
        .equ S_P_REREQ, 260             ; loops below thr after a request before asking again
        .equ S_P_SINCE, 264             ; loops since the last request
        .equ S_P_REREQS, 268            ; repeated requests
        .equ NSTATS, 68

_start:
        .word   0x600DB002
        .word   7
        .word   install                 ; 0
        .word   hello                   ; 1
        .word   play                    ; 2
        .word   stats                   ; 3
        .word   probe                   ; 4
        .word   irqtest                 ; 5
        .word   pktrun                  ; 6
        .word   0

install:
        mov_s   r0, 2
        j_s     [blink]

hello:
        ld_s    r3, [r2, 4]
        mov_s   r12, 0x53               ; 'S'
        stb_s   r12, [r3, 0]
        stb_s   r12, [r3, 1]
        mov_s   r12, 0x42               ; 'B'
        stb_s   r12, [r3, 2]
        mov_s   r12, 0x31               ; '1'
        stb_s   r12, [r3, 3]
        mov_s   r12, 4
        st_s    r12, [r2, 0]
        mov_s   r0, 3
        j_s     [blink]

; put r0 big-endian at [r3], r3 += 4
putbe:
        lsr     r12, r0, 24
        stb.ab  r12, [r3, 1]
        lsr     r12, r0, 16
        stb.ab  r12, [r3, 1]
        lsr     r12, r0, 8
        stb.ab  r12, [r3, 1]
        stb.ab  r0, [r3, 1]
        j_s     [blink]

stats:
        mov_s   r11, blink
        ld_s    r3, [r2, 4]
        mov     r10, ST
        mov     r1, NSTATS              ; no zero-overhead loop: its last instruction can't be a call
1:
        ld.ab   r0, [r10, 4]
        bl      putbe
        sub     r1, r1, 1
        brne    r1, 0, 1b
        mov     r12, NSTATS * 4
        st_s    r12, [r2, 0]
        mov_s   r0, 3
        j       [r11]

probe:
        mov_s   r11, blink
        ld_s    r3, [r2, 4]
        ld      r0, [0xF3003C]
        bl      putbe
        ld      r0, [0xF2A0B0]
        bl      putbe
        ld      r0, [0xF3002C]
        bl      putbe
        ld      r0, [0xF30034]
        bl      putbe
        ld      r0, [0xF3001C]
        bl      putbe
        ld      r0, [0xF2A00C]
        bl      putbe
        ld      r0, [0xF2A010]
        bl      putbe
        ld      r0, [0xF30004]
        bl      putbe
        mov     r12, 32
        st_s    r12, [r2, 0]
        mov_s   r0, 3
        j       [r11]

; 5: IRQ line test. param mode (1), mask (4, BE). mode 0 write 0xF2A008, 1 write 0xF2A00C,
; 2 ROM raise 0x6ADC(mask). Returns 0xF2A00C, 0xF2A010 (BE).
irqtest:
        push_s  blink
        st.a    r2, [sp, -4]
        ldb     r3, [r1, 0]
        ldb     r0, [r1, 1]
        asl     r0, r0, 24
        ldb     r12, [r1, 2]
        asl     r12, r12, 16
        or      r0, r0, r12
        ldb     r12, [r1, 3]
        asl     r12, r12, 8
        or      r0, r0, r12
        ldb     r12, [r1, 4]
        or      r0, r0, r12
        brne    r3, 0, 1f
        st      r0, [0xF2A008]
        b       3f
1:      brne    r3, 1, 2f
        st      r0, [0xF2A00C]
        b       3f
2:      jl      0x6ADC
3:      ld.ab   r2, [sp, 4]
        ld_s    r3, [r2, 4]
        ld      r0, [0xF2A00C]
        bl      putbe
        ld      r0, [0xF2A010]
        bl      putbe
        mov     r12, 8
        st_s    r12, [r2, 0]
        pop_s   blink
        mov_s   r0, 3
        j_s     [blink]

.macro BE32 rd, off
        ldb     \rd, [r1, \off]
        asl     \rd, \rd, 24
        ldb     r12, [r1, \off + 1]
        asl     r12, r12, 16
        or      \rd, \rd, r12
        ldb     r12, [r1, \off + 2]
        asl     r12, r12, 8
        or      \rd, \rd, r12
        ldb     r12, [r1, \off + 3]
        or      \rd, \rd, r12
.endm

play:
        brhs    r0, 15, 1f
        mov_s   r0, 1                   ; parameter error
        j_s     [blink]
1:
        enter_s [r13-r15, blink]
        st.a    fp, [sp, -4]
        st.a    r30, [sp, -4]
        mov     fp, ST
        BE32    r3, 0
        st      r3, [fp, S_CYC]
        BE32    r3, 4
        st      r3, [fp, S_CYCF]
        ldb     r3, [r1, 8]
        asl     r3, r3, 8
        ldb     r12, [r1, 9]
        or      r3, r3, r12
        st      r3, [fp, S_MAXMISS]
        ldb     r3, [r1, 10]
        st      r3, [fp, S_FLAGS]
        BE32    r3, 11
        st      r3, [fp, S_MASK]
        mov     r0, 0
        st      r0, [fp, S_FLIPS]
        st      r0, [fp, S_MISS]
        st      r0, [fp, S_MAXRUN]
        st      r0, [fp, S_UPD]
        st      r0, [fp, S_SUM]
        st      r0, [fp, S_WHY]
        st      r0, [fp, S_LVL]
        st      r0, [fp, S_RUN]
        st      r0, [fp, S_LVLMAX]
        ld      r13, [0xF40144]
        st      r13, [fp, S_BASE]
        ld      r3, [0xF4031C]
        st      r3, [fp, S_PA0]
        and     r14, r3, 0xFFFFF000
        mov     r0, FIFO
        st      r0, [0xF3002C]
        mov     r0, 0x3FC
        st      r0, [0xF30034]
        jl      0x64BC                  ; ClearTxFifo
        ld      r30, [fp, S_MASK]
        st      r30, [0xF2A00C]         ; IRQ low; the host sends chunk 0 unasked
        clri    r0
        st      r0, [fp, S_ST32]
        mov     r1, 0                   ; record sum
        mov     r10, 4000000            ; wait for chunk 0, ~1 s
        mov     r11, 512
2:
        ld      r0, [0xF3003C]
        brhs    r0, r11, 3f
        sub     r10, r10, 1
        brne    r10, 0, 2b
        mov     r0, 2
        st      r0, [fp, S_WHY]
        b       finish
3:
        b       take

; ---- the update loop: r15 next record, r10 records left, r11 delay, r13 base word, r14 PA
; bits above the code, r1 sum, r30 IRQ mask, fp statistics
loop:
        ld.ab   r0, [r15, 4]
        btst    r0, 31
        bne     endrec
        sexh    r2, r0
        add     r2, r2, r13
        st      r2, [0xF40144]
        lsr     r3, r0, 16
        bmsk    r3, r3, 11
        or      r3, r3, r14
        st      r3, [0xF4031C]
        add     r1, r1, r0
        sub     r10, r10, 1
        breq    r10, 0, boundary
        breq    r10, 63, irqlow
        mov     lp_count, r11
        lp      4f
        nop_s
4:
        b       loop
irqlow:
        mov     r0, 0x02000000          ; BUSY high again (what the SPI command interrupt writes)
        st      r0, [0xF24004]
        mov     lp_count, r11
        lp      5f
        nop_s
5:
        b       loop

boundary:
        ld      r0, [fp, S_UPD]
        add     r0, r0, CHUNK
        st      r0, [fp, S_UPD]
        ld      r0, [0xF3003C]
        st      r0, [fp, S_LVL]
        ld      r2, [fp, S_LVLMAX]
        brhs    r2, r0, 6f
        st      r0, [fp, S_LVLMAX]
6:
        mov     r2, 512
        brhs    r0, r2, take
        ; no complete chunk: silence for one chunk, count, give up after maxmiss in a row
        ld      r0, [fp, S_MISS]
        add     r0, r0, 1
        st      r0, [fp, S_MISS]
        ld      r0, [fp, S_RUN]
        add     r0, r0, 1
        st      r0, [fp, S_RUN]
        ld      r2, [fp, S_MAXRUN]
        brhs    r2, r0, 7f
        st      r0, [fp, S_MAXRUN]
7:
        ld      r2, [fp, S_MAXMISS]
        brhs    r0, r2, wdexit
        mov     r15, PLAY
        mov     r0, 0
        mov     lp_count, CHUNK
        lp      8f
        st.ab   r0, [r15, 4]
8:
        b       resume

take:   ; a complete chunk is in the FIFO: copy it, rewind the FIFO, ask for the next one
        mov     r2, FIFO
        mov     r15, PLAY
        mov     lp_count, CHUNK
        lp      9f
        ld.ab   r0, [r2, 4]
        st.ab   r0, [r15, 4]
9:
        st      r1, [fp, S_SUM]
        jl      0x64BC                  ; ClearTxFifo (r0-r3, r10-r12 clobbered)
        ld      r1, [fp, S_SUM]
        ld      r30, [fp, S_MASK]
        mov     r0, 0x80000000          ; BUSY low: request the next chunk
        st      r0, [0xF24004]
        ld      r0, [fp, S_FLIPS]
        add     r0, r0, 1
        st      r0, [fp, S_FLIPS]
        mov     r0, 0
        st      r0, [fp, S_RUN]
resume:
        mov     r15, PLAY
        mov     r10, CHUNK
        ld      r11, [fp, S_CYCF]
        mov     lp_count, r11
        lp      10f
        nop_s
10:
        ld      r11, [fp, S_CYC]
        b       loop

endrec:
        mov     r0, 1
        st      r0, [fp, S_WHY]
        b       finish
wdexit:
        mov     r0, 3
        st      r0, [fp, S_WHY]
finish:
        st      r1, [fp, S_SUM]
        st      r13, [0xF40144]
        ld      r0, [fp, S_PA0]
        st      r0, [0xF4031C]
        ld      r30, [fp, S_MASK]
        st      r30, [0xF2A00C]
        ld      r0, [fp, S_ST32]
        seti    r0
        ld      r0, [fp, S_FLAGS]
        bbit0   r0, 0, 11f
        mov     r0, 0
        mov     r1, 0
        mov     r2, 0
        jl      0xEB40                  ; SetFs: no carrier
11:
        ld.ab   r30, [sp, 4]
        ld.ab   fp, [sp, 4]
        mov_s   r0, 2
        leave_s [r13-r15, blink, pcl]

; ---- 6: pktrun. The OOK I/Q packet the host started (0x0293 + SetTx) plays the host's samples from
; the TX FIFO; this keeps it going: BUSY low while the FIFO level is <= thr (the host writes the
; next 512 bytes on the falling edge), and when a packet ends (0xF30900 bit 18 clears) SetTx again
; at once (ROM handler 0x101C8 with the timeout below; the FIFO keeps its contents). Ends when the
; FIFO stays empty for drymax loops (end of stream), then SetFs.
; params (BE): thr (2), maxrestarts (2), drymax (4), timeout ticks (3), rereq loops (4)
pktrun:
        brhs    r0, 15, 1f
        mov_s   r0, 1
        j_s     [blink]
1:
        enter_s [r13-r15, blink]
        st.a    fp, [sp, -4]
        st.a    r30, [sp, -4]
        mov     fp, ST
        ldb     r3, [r1, 0]
        asl     r3, r3, 8
        ldb     r12, [r1, 1]
        or      r15, r3, r12            ; r15 thr
        st      r15, [fp, S_P_THR]
        ldb     r3, [r1, 2]
        asl     r3, r3, 8
        ldb     r12, [r1, 3]
        or      r3, r3, r12
        st      r3, [fp, S_P_MAXREST]
        BE32    r3, 4
        st      r3, [fp, S_P_DRY]
        ldb     r3, [r1, 8]
        stb     r3, [fp, S_P_TO]
        ldb     r3, [r1, 9]
        stb     r3, [fp, S_P_TO + 1]
        ldb     r3, [r1, 10]
        stb     r3, [fp, S_P_TO + 2]
        BE32    r3, 11
        add     r12, fp, S_P_REREQ
        st      r3, [r12]
        mov     r3, 0
        st      r3, [r12, 4]            ; S_P_SINCE
        st      r3, [r12, 8]            ; S_P_REREQS
        mov     r0, 0
        st      r0, [fp, S_P_REST]
        st      r0, [fp, S_P_WHY]
        st      r0, [fp, S_P_WAITMAX]
        st      r0, [fp, S_P_STARTMAX]
        st      r0, [fp, S_P_LOOPS]
        st      r0, [fp, S_P_FALLS]
        st      r0, [fp, S_P_LVLMAX]
        st      r0, [fp, S_P_BUSYLO]
        add     r12, fp, S_P_F0
        st      r0, [r12]
        st      r0, [fp, S_P_TRACE]
        st      r0, [fp, S_P_TRACE + 4]
        st      r0, [fp, S_P_TRACE + 8]
        st      r0, [fp, S_P_TRACE + 12]
        st      r0, [fp, S_P_TRACE + 16]
        st      r0, [fp, S_P_TRACE + 20]
        st      r0, [fp, S_P_TRACE + 24]
        st      r0, [fp, S_P_TRACE + 28]
        mov     r0, 0xFFFF
        st      r0, [fp, S_P_LVLMIN]
        ldb     r0, [gp, 11]
        st      r0, [fp, S_P_STATE]
        ld      r0, [0xF30900]
        st      r0, [fp, S_P_ENG]
        clri    r0
        st      r0, [fp, S_ST32]
        mov     r13, 0                  ; restarts
        mov     r14, 0                  ; dry loops
2:
        ld      r0, [fp, S_P_ENG]
        bbit1   r0, 18, ploop
        mov     r0, 4
        st      r0, [fp, S_P_WHY]
        b       pend

ploop:
        ld      r0, [fp, S_P_LOOPS]
        add     r0, r0, 1
        st      r0, [fp, S_P_LOOPS]
        ld      r2, [0xF3003C]
        ld      r0, [fp, S_P_LVLMAX]
        brhs    r0, r2, 14f
        st      r2, [fp, S_P_LVLMAX]
14:
        ; request: the level falls to thr. BUSY only goes low from here (0x80000000, what the main
        ; loop writes); the host's WriteTxFifo frame takes it high again in hardware. So lower it
        ; once per crossing, never while the chunk is still arriving.
        cmp     r2, r15
        bhi     3f
        ld      r0, [fp, S_P_BUSYLO]
        breq    r0, 0, 18f
        ; still below thr after a request: the chunk was late or eaten by a dry engine. Ask again
        ; after rereq loops (more than a chunk's transfer time, so a frame in flight isn't doubled)
        add     r12, fp, S_P_REREQ
        ld      r0, [r12, 4]
        add     r0, r0, 1
        st      r0, [r12, 4]
        ld      r3, [r12]
        brlo    r0, r3, 4f
        mov     r0, 0
        st      r0, [r12, 4]
        ld      r0, [r12, 8]
        add     r0, r0, 1
        st      r0, [r12, 8]
        mov     r0, 0x02000000          ; re-arm as for a first request, or the chunk won't land
        st      r0, [0xF24004]
        mov     r0, 0x20
        sr      r0, [0x68A]
        sr      r0, [0x688]
        mov     r0, 1
        jl      0x10F94
        ld      r2, [0xF3003C]
        mov     r0, 0x80000000
        st      r0, [0xF24004]
        b       4f
18:
        ; re-arm the SPI FIFO path as ClearTxFifo does (0x10F94: 0xF24020 bit 2, IRQ line 0x20 via
        ; aux 0x68A/0x681) after acknowledging line 0x20 as the ROM's ISR 0x7720 does (aux 0x688)
        mov     r0, 0x02000000          ; acknowledge the SPI interrupt (as the ROM's ISR 0x7720, then BUSY low)
        st      r0, [0xF24004]
        mov     r0, 0x20
        sr      r0, [0x68A]
        sr      r0, [0x688]
        mov     r0, 1
        jl      0x10F94
        ld      r2, [0xF3003C]
        mov     r0, 0x80000000
        st      r0, [0xF24004]
        mov     r0, 1
        st      r0, [fp, S_P_BUSYLO]
        add     r12, fp, S_P_REREQ
        mov     r0, 0
        st      r0, [r12, 4]
        ld      r0, [fp, S_P_FALLS]
        add     r3, fp, S_P_F0
        ld      r3, [r3]
        sub     r3, r0, r3
        brhs    r3, 4, 15f
        asl     r3, r3, 3
        add     r3, r3, fp
        st      r2, [r3, S_P_TRACE]
15:
        add     r0, r0, 1
        st      r0, [fp, S_P_FALLS]
        b       4f
3:
        ; above thr: the chunk is arriving. Arm the next request only once the level is clearly
        ; above thr (hysteresis), so a dip while the frame is still running can't ask twice
        add     r0, r15, 128
        brls    r2, r0, 4f
        mov     r0, 0                   ; (no register write here: the frame may still be running)
        st      r0, [fp, S_P_BUSYLO]
4:
        ld      r0, [fp, S_P_FALLS]     ; highest level since the last fall
        add     r3, fp, S_P_F0
        ld      r3, [r3]
        sub     r0, r0, r3
        breq    r0, 0, 16f
        brhi    r0, 4, 16f
        sub     r0, r0, 1
        asl     r3, r0, 3
        add     r3, r3, fp
        ld      r0, [r3, S_P_TRACE + 4]
        brhs    r0, r2, 16f
        st      r2, [r3, S_P_TRACE + 4]
16:
        brne    r2, 0, 5f
        add     r14, r14, 1
        ld      r0, [fp, S_P_DRY]
        brlo    r14, r0, 6f
        mov     r0, 1
        st      r0, [fp, S_P_WHY]
        b       pend
5:
        mov     r14, 0
        ld      r0, [fp, S_P_LVLMIN]
        brhs    r2, r0, 6f
        st      r2, [fp, S_P_LVLMIN]
6:
        ld      r0, [0xF30900]
        btst    r0, 18
        bne     ploop
        ; packet ended. With the FIFO empty the stream is over: stop instead of restarting.
        brne    r14, 0, 17f
        add     r13, r13, 1
        st      r13, [fp, S_P_REST]
        ld      r0, [fp, S_P_MAXREST]
        brls    r13, r0, 7f
        mov     r0, 2
        st      r0, [fp, S_P_WHY]
        b       pend
7:
        ld      r0, [fp, S_ST32]
        seti    r0
        ld      r12, [fp, S_P_STATE]
        mov     r10, 0
8:
        add     r10, r10, 1
        ldb     r0, [gp, 11]
        brne    r0, r12, 9f
        brlo    r10, 64, 8b             ; the ROM leaves TX in its main loop, not here: barely wait
9:
        ld      r0, [fp, S_P_WAITMAX]
        brhs    r0, r10, 10f
        st      r10, [fp, S_P_WAITMAX]
10:
        mov     r12, 0
        bl      pdump
        mov     r0, 0                   ; the ROM's TX_DONE handling (fallback FS) runs in its main loop,
        mov     r1, 0                   ; which is parked under this command: do it here, then SetTx
        mov     r2, 0
        jl      0xEB40                  ; SetFs
        mov     r0, 3
        add     r1, fp, S_P_TO
        mov     r2, 0
        jl      0x101C8                 ; SetTx handler
        clri    r0
        mov     r12, 24
        bl      pdump
        ld      r0, [fp, S_P_FALLS]     ; trace the first requests after this restart
        add     r12, fp, S_P_F0
        st      r0, [r12]
        mov     r0, 0
        st      r0, [fp, S_P_TRACE]
        st      r0, [fp, S_P_TRACE + 4]
        st      r0, [fp, S_P_TRACE + 8]
        st      r0, [fp, S_P_TRACE + 12]
        st      r0, [fp, S_P_TRACE + 16]
        st      r0, [fp, S_P_TRACE + 20]
        st      r0, [fp, S_P_TRACE + 24]
        st      r0, [fp, S_P_TRACE + 28]
        mov     r10, 0
11:
        add     r10, r10, 1
        ld      r0, [0xF30900]
        bbit1   r0, 18, 12f
        brlo    r10, 200000, 11b
        mov     r0, 3
        st      r0, [fp, S_P_WHY]
        b       pend
12:
        ld      r0, [fp, S_P_STARTMAX]
        brhs    r0, r10, 13f
        st      r10, [fp, S_P_STARTMAX]
13:
        b       ploop

17:
        mov     r0, 1
        st      r0, [fp, S_P_WHY]
pend:
        ld      r0, [fp, S_ST32]
        seti    r0
        mov     r0, 0
        mov     r1, 0
        mov     r2, 0
        jl      0xEB40                  ; SetFs: carrier off
        ld.ab   r30, [sp, 4]
        ld.ab   fp, [sp, 4]
        mov_s   r0, 2
        leave_s [r13-r15, blink, pcl]

; r13 = restart number (1-based), r12 = 0 before / 24 after: dump 6 registers for restarts 1 and 2
pdump:
        brhi    r13, 2, 1f
        sub     r3, r13, 1
        mpy     r3, r3, 48
        add     r3, r3, r12
        add     r3, r3, fp
        add     r3, r3, S_P_REGS
        ld      r0, [0xF30838]
        st.ab   r0, [r3, 4]
        ld      r0, [0xF30800]
        st.ab   r0, [r3, 4]
        ld      r0, [0xF30904]
        st.ab   r0, [r3, 4]
        ld      r0, [0xF30014]
        st.ab   r0, [r3, 4]
        ld      r0, [0xF30010]
        st.ab   r0, [r3, 4]
        ld      r0, [0xF3003C]
        st.ab   r0, [r3, 4]
1:
        j_s     [blink]
