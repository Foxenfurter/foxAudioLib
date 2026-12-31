//go:build goexperiment.simd && amd64

// Package: github.com/Foxenfurter/foxAudioLib/foxStreamResampler
// filename poly_avx2.go
//
// The AVX2 sums. Mul then Add, unfused, as Go compiles pushScalar on amd64. The upper halves of the registers are
// cleared before the SSE2 code after them, which Go does not do itself.
package foxStreamResampler

import (
	"simd/archsimd"
	"unsafe"
)

var haveSIMD = archsimd.X86.AVX2()

// sums4: four outputs' four sums over their first n4 taps (a multiple of 4, at most each slice's length), each
// output's in one Float64x4, stored to s0..s3; then the upper halves cleared.
func sums4(s0, s1, s2, s3 *[4]float64, h0, h1, h2, h3, w0, w1, w2, w3 []float64, n4 int) {
	q0, q1, q2, q3 := unsafe.Pointer(&h0[0]), unsafe.Pointer(&h1[0]), unsafe.Pointer(&h2[0]), unsafe.Pointer(&h3[0])
	p0, p1, p2, p3 := unsafe.Pointer(&w0[0]), unsafe.Pointer(&w1[0]), unsafe.Pointer(&w2[0]), unsafe.Pointer(&w3[0])
	var c0, c1, c2, c3 archsimd.Float64x4
	for off, end := uintptr(0), uintptr(n4)*8; off < end; off += 32 {
		c0 = c0.Add(at4(q0, off).Mul(at4(p0, off)))
		c1 = c1.Add(at4(q1, off).Mul(at4(p1, off)))
		c2 = c2.Add(at4(q2, off).Mul(at4(p2, off)))
		c3 = c3.Add(at4(q3, off).Mul(at4(p3, off)))
	}
	c0.StoreArray(s0)
	c1.StoreArray(s1)
	c2.StoreArray(s2)
	c3.StoreArray(s3)
	archsimd.ClearAVXUpperBits()
}

// sums1: sums4 for one output.
func sums1(s *[4]float64, h, w []float64, n4 int) {
	q, p := unsafe.Pointer(&h[0]), unsafe.Pointer(&w[0])
	var c archsimd.Float64x4
	for off, end := uintptr(0), uintptr(n4)*8; off < end; off += 32 {
		c = c.Add(at4(q, off).Mul(at4(p, off)))
	}
	c.StoreArray(s)
	archsimd.ClearAVXUpperBits()
}

// at4: the four float64s off bytes on from p.
func at4(p unsafe.Pointer, off uintptr) archsimd.Float64x4 {
	return archsimd.LoadFloat64x4Array((*[4]float64)(unsafe.Add(p, off)))
}
