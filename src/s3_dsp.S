// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// ESP32-S3 vector kernel (PIE, 128-bit) of the int16 front end: see
// Int16CicMixer in channelizer.h and its portable reference cicDotPortable
// in channelizer.cpp, which this must match bit for bit.
//
// Provenance: authored for the ESP32-S3 tracker port from Espressif's
// ESP32-S3 PIE instruction set (the instruction forms are the ones the
// first-party sdr-fox-node firmware already runs on this core).

	.text

// void sonde_s3_cicdot(const int16_t *x, const int16_t *coef, int32_t *out,
//                      int nout, int step_bytes, int shift);
//
//   out[2m]   = sat32((round + sum_{i<48} A[i] * x[i + m * step_bytes / 2]) >> shift)
//   out[2m+1] = the same with B;  round = 1 << (shift - 1), shift >= 1
//
// coef: 16-byte aligned, A[48] followed by B[48]. x: any address; up to 31
// bytes past each window are read (and ignored), so they must be readable.
// The six data vectors of a window are extracted once (aligned loads,
// funnel-shifted by the address's low bits) and used for both sums.
	.align	4
	.global	sonde_s3_cicdot
	.type	sonde_s3_cicdot, @function
sonde_s3_cicdot:
	entry	a1, 32
	movi	a15, 1
	addi	a8, a7, -1
	ssl	a8
	sll	a15, a15		// a15 = 1 << (shift - 1)
	movi	a8, 0
	beqz	a5, .Lcd_end
.Lcd_out:
	mov	a9, a2
	ee.ld.128.usar.ip	q7, a9, 16	// SAR_BYTE = x & 15
	ee.ld.128.usar.ip	q6, a9, 16
	ee.src.q	q0, q7, q6
	ee.ld.128.usar.ip	q7, a9, 16
	ee.src.q	q1, q6, q7
	ee.ld.128.usar.ip	q6, a9, 16
	ee.src.q	q2, q7, q6
	ee.ld.128.usar.ip	q7, a9, 16
	ee.src.q	q3, q6, q7
	ee.ld.128.usar.ip	q6, a9, 16
	ee.src.q	q4, q7, q6
	ee.ld.128.usar.ip	q7, a9, 16
	ee.src.q	q5, q6, q7
	mov	a10, a3
	wur.accx_0	a15			// ACCX = round (40 bits: low 32, high 8)
	wur.accx_1	a8
	ee.vld.128.ip	q6, a10, 16		// A0
	ee.vmulas.s16.accx.ld.ip	q7, a10, 16, q0, q6
	ee.vmulas.s16.accx.ld.ip	q6, a10, 16, q1, q7
	ee.vmulas.s16.accx.ld.ip	q7, a10, 16, q2, q6
	ee.vmulas.s16.accx.ld.ip	q6, a10, 16, q3, q7
	ee.vmulas.s16.accx.ld.ip	q7, a10, 16, q4, q6
	ee.vmulas.s16.accx.ld.ip	q6, a10, 16, q5, q7	// loads B0
	ee.srs.accx	a11, a7, 0
	s32i	a11, a4, 0
	wur.accx_0	a15
	wur.accx_1	a8
	ee.vmulas.s16.accx.ld.ip	q7, a10, 16, q0, q6
	ee.vmulas.s16.accx.ld.ip	q6, a10, 16, q1, q7
	ee.vmulas.s16.accx.ld.ip	q7, a10, 16, q2, q6
	ee.vmulas.s16.accx.ld.ip	q6, a10, 16, q3, q7
	ee.vmulas.s16.accx.ld.ip	q7, a10, 16, q4, q6
	ee.vmulas.s16.accx	q5, q7
	ee.srs.accx	a11, a7, 0
	s32i	a11, a4, 4
	addi	a4, a4, 8
	add	a2, a2, a6
	addi	a5, a5, -1
	bnez	a5, .Lcd_out
.Lcd_end:
	retw.n
	.size	sonde_s3_cicdot, . - sonde_s3_cicdot
