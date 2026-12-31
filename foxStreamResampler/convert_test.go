package foxStreamResampler

import (
	"math"
	"testing"
)

// TestConvert: every linear-phase filter gives the input's level, exact timing and round(n*out/in) frames.
func TestConvert(t *testing.T) {
	for _, r := range [][2]int{{44100, 48000}, {48000, 44100}, {44100, 96000}, {44100, 192000}, {48000, 192000}, {96000, 48000},
		{192000, 96000}, {192000, 48000}, {176400, 96000}, {192000, 44100}, {88200, 48000}, {44100, 44100}} {
		for _, c := range []Choice{Steep(r[0], r[1]), {Length: Wide}} {
			in, out := r[0], r[1]
			n := in/2 + 7
			x := [][]float64{make([]float64, n), make([]float64, n)}
			tone := func(i, rate, ch int) float64 {
				return (0.5 + 0.25*float64(ch)) * math.Sin(2*math.Pi*10000*float64(i)/float64(rate))
			}
			for i := 0; i < n; i++ {
				x[0][i], x[1][i] = tone(i, in, 0), tone(i, in, 1)
			}
			y, err := Convert(x, in, out, c)
			if err != nil {
				t.Fatal(err)
			}
			if want := int(math.Round(float64(n) * float64(out) / float64(in))); len(y[0]) != want || len(y[1]) != want {
				t.Errorf("%d to %d: %d and %d frames, want %d", in, out, len(y[0]), len(y[1]), want)
			}
			worst := 0.0
			for ch := range y {
				for i := len(y[ch]) / 4; i < len(y[ch])*3/4; i++ {
					worst = math.Max(worst, math.Abs(y[ch][i]-tone(i, out, ch)))
				}
			}
			if worst > 1e-7 {
				t.Errorf("%d to %d, %s: off the ideal tone by %.2g", in, out, c, worst)
			}
		}
	}
}
