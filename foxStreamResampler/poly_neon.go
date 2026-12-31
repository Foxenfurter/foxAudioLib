//go:build goexperiment.simd && arm64

// Package: github.com/Foxenfurter/foxAudioLib/foxStreamResampler
// filename poly_neon.go
//
// The NEON sums: poly_avx2.go's with each output's four sums in two Float64x2. Fused multiply-adds, as Go compiles
// pushScalar on arm64, so the bits are the same. Every arm64 CPU has NEON; the 32-bit arm build uses pushScalar.
package foxStreamResampler

import (
	"simd/archsimd"
	"unsafe"
)

const haveSIMD = true

// sums4: four outputs' four sums over their first n4 taps (a multiple of 4, at most each slice's length), s0..s3.
func sums4(s0, s1, s2, s3 *[4]float64, h0, h1, h2, h3, w0, w1, w2, w3 []float64, n4 int) {
	q0, q1, q2, q3 := unsafe.Pointer(&h0[0]), unsafe.Pointer(&h1[0]), unsafe.Pointer(&h2[0]), unsafe.Pointer(&h3[0])
	p0, p1, p2, p3 := unsafe.Pointer(&w0[0]), unsafe.Pointer(&w1[0]), unsafe.Pointer(&w2[0]), unsafe.Pointer(&w3[0])
	var a0, a1, a2, a3, b0, b1, b2, b3 archsimd.Float64x2
	for off, end := uintptr(0), uintptr(n4)*8; off < end; off += 32 {
		a0 = at2(q0, off).MulAdd(at2(p0, off), a0)
		a1 = at2(q1, off).MulAdd(at2(p1, off), a1)
		a2 = at2(q2, off).MulAdd(at2(p2, off), a2)
		a3 = at2(q3, off).MulAdd(at2(p3, off), a3)
		b0 = at2(q0, off+16).MulAdd(at2(p0, off+16), b0)
		b1 = at2(q1, off+16).MulAdd(at2(p1, off+16), b1)
		b2 = at2(q2, off+16).MulAdd(at2(p2, off+16), b2)
		b3 = at2(q3, off+16).MulAdd(at2(p3, off+16), b3)
	}
	store4(s0, a0, b0)
	store4(s1, a1, b1)
	store4(s2, a2, b2)
	store4(s3, a3, b3)
}

// sums1: sums4 for one output.
func sums1(s *[4]float64, h, w []float64, n4 int) {
	q, p := unsafe.Pointer(&h[0]), unsafe.Pointer(&w[0])
	var a, b archsimd.Float64x2
	for off, end := uintptr(0), uintptr(n4)*8; off < end; off += 32 {
		a = at2(q, off).MulAdd(at2(p, off), a)
		b = at2(q, off+16).MulAdd(at2(p, off+16), b)
	}
	store4(s, a, b)
}

func store4(s *[4]float64, a, b archsimd.Float64x2) {
	a.StoreArray((*[2]float64)(s[:2]))
	b.StoreArray((*[2]float64)(s[2:]))
}

// at2: the two float64s off bytes on from p.
func at2(p unsafe.Pointer, off uintptr) archsimd.Float64x2 {
	return archsimd.LoadFloat64x2Array((*[2]float64)(unsafe.Add(p, off)))
}
