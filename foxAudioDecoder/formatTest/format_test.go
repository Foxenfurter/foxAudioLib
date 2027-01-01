package formatTest

import (
	"bytes"
	"encoding/binary"
	"math"
	"os"
	"path/filepath"
	"runtime"
	"testing"
	"time"

	"github.com/Foxenfurter/foxAudioLib/foxAudioDecoder"
)

const (
	formatTestRate = 44100
	wavPCM         = 1
	wavFloat       = 3
	wavExtensible  = 0xFFFE
)

// formatTestValues can be stored exactly in every format tested.
var formatTestValues = []float64{0, 0.5, -0.5, 0.25, -0.25, 0.75, -1, 1.0 / 32768, -1.0 / 32768}

// formatTestAudio stores each value in the left channel and the same values in reverse order in the right.
func formatTestAudio(code, bits int, order binary.ByteOrder) []byte {
	var b bytes.Buffer
	put := func(v float64) {
		switch {
		case code == wavFloat && bits == 32:
			binary.Write(&b, order, float32(v))
		case code == wavFloat:
			binary.Write(&b, order, v)
		case bits == 16:
			binary.Write(&b, order, int16(v*(1<<15)))
		case bits == 24:
			var word [4]byte
			order.PutUint32(word[:], uint32(int32(v*(1<<23))))
			if order == binary.ByteOrder(binary.BigEndian) {
				b.Write(word[1:])
			} else {
				b.Write(word[:3])
			}
		default:
			binary.Write(&b, order, int32(v*(1<<31)))
		}
	}
	for i := range formatTestValues {
		put(formatTestValues[i])
		put(formatTestValues[len(formatTestValues)-1-i])
	}
	return b.Bytes()
}

// formatTestWav has a plain header, or an extensible one that gives the format in its sub-format ID.
func formatTestWav(code, bits int, extensible bool) []byte {
	audio := formatTestAudio(code, bits, binary.LittleEndian)
	var b bytes.Buffer
	le := func(v any) { binary.Write(&b, binary.LittleEndian, v) }
	size, tag := 16, code
	if extensible {
		size, tag = 40, wavExtensible
	}
	b.WriteString("RIFF")
	le(uint32(20 + size + len(audio)))
	b.WriteString("WAVEfmt ")
	le(uint32(size))
	le([]uint16{uint16(tag), 2})
	le([]uint32{formatTestRate, uint32(formatTestRate * 2 * bits / 8)})
	le([]uint16{uint16(2 * bits / 8), uint16(bits)})
	if extensible {
		le([]uint16{22, uint16(bits)})
		le(uint32(3)) // left and right
		le(uint16(code))
		b.Write([]byte{0, 0, 0, 0, 0x10, 0, 0x80, 0, 0, 0xAA, 0, 0x38, 0x9B, 0x71})
	}
	b.WriteString("data")
	le(uint32(len(audio)))
	b.Write(audio)
	return b.Bytes()
}

// TestSampleFormats checks that whole-number and float samples are told apart. 32-bit whole numbers
// read as float play as loud noise.
func TestSampleFormats(t *testing.T) {
	tests := []struct {
		name      string
		format    string
		bits      int
		bigEndian bool
		content   []byte
	}{
		{"raw 16", "PCM", 16, false, formatTestAudio(wavPCM, 16, binary.LittleEndian)},
		{"raw 24", "PCM", 24, false, formatTestAudio(wavPCM, 24, binary.LittleEndian)},
		{"raw 32", "PCM", 32, false, formatTestAudio(wavPCM, 32, binary.LittleEndian)},
		{"raw 32 big-endian", "PCM", 32, true, formatTestAudio(wavPCM, 32, binary.BigEndian)},
		{"wav 32", "WAV", 32, false, formatTestWav(wavPCM, 32, false)},
		{"wav float 32", "WAV", 32, false, formatTestWav(wavFloat, 32, false)},
		{"wav float 64", "WAV", 64, false, formatTestWav(wavFloat, 64, false)},
		{"wav extensible 16", "WAV", 16, false, formatTestWav(wavPCM, 16, true)},
		{"wav extensible 24", "WAV", 24, false, formatTestWav(wavPCM, 24, true)},
		{"wav extensible 32", "WAV", 32, false, formatTestWav(wavPCM, 32, true)},
		{"wav extensible float 32", "WAV", 32, false, formatTestWav(wavFloat, 32, true)},
		{"wav extensible float 64", "WAV", 64, false, formatTestWav(wavFloat, 64, true)},
	}
	dir, err := os.MkdirTemp("", "foxformat")
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() {
		runtime.GC() // the decoder leaves its file open, and Windows cannot delete an open file
		time.Sleep(50 * time.Millisecond)
		os.RemoveAll(dir)
	})
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			path := filepath.Join(dir, tt.name)
			if err := os.WriteFile(path, tt.content, 0o600); err != nil {
				t.Fatal(err)
			}
			d := &foxAudioDecoder.AudioDecoder{Type: tt.format, Filename: path, DebugFunc: func(string) {},
				SampleRate: formatTestRate, BitDepth: tt.bits, NumChannels: 2, BigEndian: tt.bigEndian}
			if err := d.Initialise(); err != nil {
				t.Fatal(err)
			}
			samples := make(chan [][]float64, 1)
			done := make(chan error, 1)
			go func() { done <- d.DecodeSamples(samples); close(samples) }()
			var got [2][]float64
			for block := range samples {
				got[0] = append(got[0], block[0]...)
				got[1] = append(got[1], block[1]...)
			}
			if err := <-done; err != nil {
				t.Fatal(err)
			}
			n := len(formatTestValues)
			if len(got[0]) != n || len(got[1]) != n {
				t.Fatalf("%d/%d frames, want %d", len(got[0]), len(got[1]), n)
			}
			for i, want := range formatTestValues {
				if math.Abs(got[0][i]-want) > 1e-9 {
					t.Errorf("left %d = %v, want %v", i, got[0][i], want)
				}
				if want := formatTestValues[n-1-i]; math.Abs(got[1][i]-want) > 1e-9 {
					t.Errorf("right %d = %v, want %v", i, got[1][i], want)
				}
			}
		})
	}
}
