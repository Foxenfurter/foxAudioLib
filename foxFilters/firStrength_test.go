package foxFilters

import "testing"

// The unfiltered part must be in time with an impulse that starts late: blending in a plain click changes nothing.
func TestFIRStrengthDryDelay(t *testing.T) {
	click := [][]float64{{0, 0, 0, 1, 0}}
	got := ApplyFIRStrengthToImpulse(click, 50, 3)
	for i, want := range click[0] {
		if got[0][i] != want {
			t.Errorf("sample %d is %v, want %v", i, got[0][i], want)
		}
	}
}
