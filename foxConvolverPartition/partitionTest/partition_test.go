// Package partitionTest checks the partitioned convolver against plain direct convolution.
// It needs no files and writes none.
package partitionTest

import (
	"fmt"
	"math"
	"math/cmplx"
	"math/rand"
	"testing"

	foxConvolver "github.com/Foxenfurter/foxAudioLib/foxConvolverPartition"
)

const (
	partition = 256 // small, so direct convolution stays quick
	tolerance = 1e-9
)

func noise(seed int64, n int) []float64 {
	r := rand.New(rand.NewSource(seed))
	out := make([]float64, n)
	for i := range out {
		out[i] = 2*r.Float64() - 1
	}
	return out
}

// direct is textbook convolution, cut to the length of the signal as the convolver's output is.
func direct(signal, impulse []float64) []float64 {
	out := make([]float64, len(signal))
	for i := range out {
		for j := 0; j < len(impulse) && j <= i; j++ {
			out[i] += impulse[j] * signal[i-j]
		}
	}
	return out
}

// play sends one track through the convolver in blocks of the given size.
func play(pc *foxConvolver.PartitionedConvolver, signal []float64, block int) []float64 {
	in, out := make(chan []float64), make(chan []float64)
	go func() {
		for len(signal) > 0 {
			n := min(block, len(signal))
			in <- signal[:n]
			signal = signal[n:]
		}
		close(in)
	}()
	go func() { pc.ConvolveChannel(in, out); close(out) }()
	var blocks [][]float64 // copied only once playing ends, to catch a block overwritten after it was sent
	for b := range out {
		blocks = append(blocks, b)
	}
	var got []float64
	for _, b := range blocks {
		got = append(got, b...)
	}
	return got
}

func compare(t *testing.T, got, want []float64) {
	t.Helper()
	if len(got) != len(want) {
		t.Fatalf("%d samples out, want %d", len(got), len(want))
	}
	for i := range want {
		if !(math.Abs(got[i]-want[i]) <= tolerance) {
			t.Fatalf("sample %d = %v, want %v", i, got[i], want[i])
		}
	}
}

func TestMatchesDirectConvolution(t *testing.T) {
	for _, taps := range []int{0, 1, partition - 1, partition, partition + 1, 2 * partition, 7*partition/2 + 3} {
		for _, length := range []int{1, partition - 1, partition, partition + 1, 10*partition + 77} {
			for _, block := range []int{1, 100, partition, 1000} {
				t.Run(fmt.Sprintf("taps=%d/length=%d/block=%d", taps, length, block), func(t *testing.T) {
					foxConvolver.SetPartitionSizes(partition)
					impulse, signal := noise(1, taps), noise(2, length)
					want := direct(signal, impulse)
					if taps == 0 {
						want = signal // no filter: passed through unchanged
					}
					compare(t, play(foxConvolver.NewPartitionedConvolver(impulse, 0), signal, block), want)
				})
			}
		}
	}
}

// The partition sizes the engine really uses, chosen from the sample rate.
func TestRealPartitionSizes(t *testing.T) {
	for _, rate := range []int{44100, 96000, 192000} {
		t.Run(fmt.Sprint(rate), func(t *testing.T) {
			pc := foxConvolver.NewPartitionedConvolver([]float64{1}, rate)
			size := foxConvolver.PartitionedChunkSize
			impulse, signal := noise(3, 2*size+size/3), noise(4, 4*size+123)
			pc = foxConvolver.NewPartitionedConvolver(impulse, rate)
			compare(t, play(pc, signal, rate/10), direct(signal, impulse))
		})
	}
}

// Each track runs in a new engine process. The state is saved at the end of one and loaded by the
// next, whose filter may be freshly built or come from the saved filter. Played one after another,
// the tracks must match the same audio played as one.
func TestGaplessHandOver(t *testing.T) {
	albums := map[string][]int{
		"whole partitions":       {4 * partition, 5 * partition},
		"part of a partition":    {4*partition + 100, 5*partition + 31},
		"one sample over":        {4*partition + 1, 4*partition - 1, 6 * partition},
		"one sample short":       {4*partition - 1, 6 * partition},
		"tracks under a chunk":   {50, 60, 70, 80, 3 * partition},
		"shorter than the taps":  {partition + 9, partition + 9, partition + 9, 8 * partition},
		"single sample tracks":   {1, 1, 1, 2 * partition},
		"fills the partition up": {partition + 100, partition - 100, 3*partition + 5},
	}
	for name, tracks := range albums {
		for _, taps := range []int{0, 1, partition, 7*partition/2 + 3} {
			for _, savedFilter := range []bool{false, true} {
				t.Run(fmt.Sprintf("%s/taps=%d/savedFilter=%v", name, taps, savedFilter), func(t *testing.T) {
					foxConvolver.SetPartitionSizes(partition)
					total := 0
					for _, n := range tracks {
						total += n
					}
					impulse, signal := noise(5, taps), noise(6, total)
					want := direct(signal, impulse)
					if taps == 0 {
						want = signal
					}
					var saved, state []byte
					var audio []float64
					rest := signal
					for i, n := range tracks {
						pc := foxConvolver.NewPartitionedConvolver(impulse, 0)
						if savedFilter {
							var err error
							if saved, err = pc.GobEncode(); err != nil {
								t.Fatal(err)
							}
							pc = &foxConvolver.PartitionedConvolver{}
							if err = pc.GobDecode(saved); err != nil {
								t.Fatal(err)
							}
						}
						if i > 0 {
							if err := pc.DecodeState(state); err != nil {
								t.Fatal(err)
							}
						}
						track := play(pc, rest[:n], 100)
						if len(track) != n {
							t.Fatalf("track %d: %d samples out, want %d", i+1, len(track), n)
						}
						audio = append(audio, track...)
						rest = rest[n:]
						var err error
						if state, err = pc.EncodeState(); err != nil {
							t.Fatal(err)
						}
					}
					compare(t, audio, want)
				})
			}
		}
	}
}

// MaxGain sets the level of the whole filter, so it has to be the peak of the whole response and not
// depend on how the filter was cut into partitions.
func TestMaxGain(t *testing.T) {
	tone := make([]float64, 5*partition) // its gain builds up over all five partitions
	const freq = 0.0123456               // cycles per sample, between FFT bins
	for i := range tone {
		tone[i] = math.Cos(2*math.Pi*freq*float64(i)) * math.Pow(math.Sin(math.Pi*float64(i)/float64(len(tone))), 2) / 100
	}
	want := 0.0
	for f := freq - 0.0005; f <= freq+0.0005; f += 1e-6 {
		var sum complex128
		for i, v := range tone {
			sum += complex(v, 0) * cmplx.Exp(complex(0, -2*math.Pi*f*float64(i)))
		}
		want = math.Max(want, cmplx.Abs(sum))
	}
	for _, size := range []int{partition, 4 * partition, 16 * partition} {
		foxConvolver.SetPartitionSizes(size)
		got := foxConvolver.NewPartitionedConvolver(tone, 0).MaxGain
		if db := 20 * math.Log10(got/want); math.Abs(db) > 0.001 {
			t.Errorf("partition size %d: MaxGain %.5f, want %.5f (%.3f dB out)", size, got, want, db)
		}
	}
}

// The filter can be changed between saving the state and loading it. A state that does not fit must be
// refused, and the track then plays as if there had been none.
func TestStateFromAnotherFilter(t *testing.T) {
	const short, long = partition / 2, 7*partition/2 + 3
	for _, c := range []struct {
		name               string
		oldTaps, newTaps   int
		oldChunk, newChunk int
	}{
		{"to a longer filter", short, long, partition, partition},
		{"to a shorter filter", long, short, partition, partition},
		{"from no filter", 0, long, partition, partition},
		{"to larger partitions", short, short, partition, 2 * partition},
		{"to smaller partitions", short, short, 2 * partition, partition},
	} {
		t.Run(c.name, func(t *testing.T) {
			foxConvolver.SetPartitionSizes(c.oldChunk)
			before := foxConvolver.NewPartitionedConvolver(noise(7, c.oldTaps), 0)
			play(before, noise(8, 6*partition+50), 100)
			state, err := before.EncodeState()
			if err != nil {
				t.Fatal(err)
			}

			foxConvolver.SetPartitionSizes(c.newChunk)
			impulse, signal := noise(9, c.newTaps), noise(10, 9*partition+20)
			pc := foxConvolver.NewPartitionedConvolver(impulse, 0)
			if pc.DecodeState(state) == nil {
				t.Error("the state was accepted")
			}
			compare(t, play(pc, signal, 100), direct(signal, impulse))
		})
	}
}
