package foxResampler

import (
	"encoding/binary"
	"math"
	"math/cmplx"
	"os"
	"path/filepath"
	"testing"
)

func writeImpulse(t *testing.T, rate int, samples []float32) string {
	t.Helper()
	path := filepath.Join(t.TempDir(), "impulse.wav")
	f, err := os.Create(path)
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	size := uint32(4 * len(samples))
	for _, v := range []any{[]byte("RIFF"), 36 + size, []byte("WAVEfmt "), uint32(16), uint16(3), uint16(1),
		uint32(rate), uint32(rate * 4), uint16(4), uint16(32), []byte("data"), size, samples} {
		if err := binary.Write(f, binary.LittleEndian, v); err != nil {
			t.Fatal(err)
		}
	}
	return path
}

// responseDB is the gain in dB that samples have as a filter.
func responseDB(samples []float64, rate int, hz float64) float64 {
	var sum complex128
	for i, v := range samples {
		sum += cmplx.Rect(v, -2*math.Pi*hz*float64(i)/float64(rate))
	}
	return 20 * math.Log10(cmplx.Abs(sum))
}

// A resampled impulse must keep its gain at every frequency wherever it peaks, and only be delayed if it peaks at its start.
func TestResampledImpulseKeepsResponse(t *testing.T) {
	for _, peakAt := range []int{0, 5, 2000} {
		impulse := make([]float32, 4096)
		original := make([]float64, 4096)
		for i := peakAt; i < len(impulse); i++ {
			impulse[i] = float32(0.5 * math.Exp(-float64(i-peakAt)/3))
			original[i] = float64(impulse[i])
		}
		path := writeImpulse(t, 44100, impulse)
		for _, rate := range []int{44100, 48000, 96000, 192000} {
			r := NewResampler()
			r.ToSampleRate = rate
			got, err := r.ReadnResampleFile2Buffer(path)
			if err != nil {
				t.Fatal(err)
			}
			if want := peakAt < 100 && rate != 44100; r.LeadAdded != want {
				t.Errorf("peak at %d, %d Hz: LeadAdded is %t", peakAt, rate, r.LeadAdded)
			}
			lead := 0
			if r.LeadAdded {
				lead = LeadSamples(rate)
			}
			peak := 0
			for i, v := range got[0] {
				if v > got[0][peak] {
					peak = i
				}
			}
			if want := lead + peakAt*rate/44100; peak < want-1 || peak > want+rate/44100+1 {
				t.Errorf("peak at %d, %d Hz: now at %d, want about %d", peakAt, rate, peak, want)
			}
			for _, hz := range []float64{50, 1000, 5000, 10000, 15000, 20000} {
				if d := responseDB(got[0], rate, hz) - responseDB(original, 44100, hz); math.Abs(d) > 0.1 {
					t.Errorf("peak at %d, %d Hz: %.0f Hz is off by %.3f dB", peakAt, rate, hz, d)
				}
			}
		}
	}
}
