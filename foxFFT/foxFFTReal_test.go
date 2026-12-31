package foxFFT

import (
	"math/rand"
	"testing"
)

// The 16384 plan is only a faster route: it must give exactly what the general code gives.
func TestRealPlan16384SameBits(t *testing.T) {
	const N = RealFFTSize16384
	const M = N / 2
	plan := getRealPlan(N)
	if plan == nil {
		t.Fatal("no plan for 16384")
	}
	r := rand.New(rand.NewSource(1))
	work := make([]complex128, M)
	for i := range work {
		work[i] = complex(r.NormFloat64(), r.NormFloat64())
	}
	want, got := make([]complex128, M+1), make([]complex128, M+1)
	realPostProcessGeneric(append([]complex128{}, work...), want, N)
	realPostProcess(append([]complex128{}, work...), got, plan)
	for i := range want {
		if got[i] != want[i] {
			t.Fatalf("forward bin %d is %v, want %v", i, got[i], want[i])
		}
	}
	wantBack, gotBack := make([]complex128, M), make([]complex128, M)
	realPreProcessInverseGeneric(want, wantBack, N)
	realPreProcessInverse(want, gotBack, plan)
	for i := range wantBack {
		if gotBack[i] != wantBack[i] {
			t.Fatalf("inverse bin %d is %v, want %v", i, gotBack[i], wantBack[i])
		}
	}
}
