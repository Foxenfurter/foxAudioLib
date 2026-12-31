package foxAdapterEncoder

import (
	"bytes"
	"errors"
	"fmt"
	"io"
	"os"
	"strings"
	"testing"
	"time"
)

// The test binary stands in for sox: with FAKE_SOX set it plays that part instead of running tests.
func TestMain(m *testing.M) {
	switch os.Getenv("FAKE_SOX") {
	case "":
		os.Exit(m.Run())
	case "ok": // reads everything, warns, succeeds
		fmt.Fprintln(os.Stderr, "sox WARN: harmless")
		io.Copy(io.Discard, os.Stdin)
		fmt.Print("AUDIO")
	case "failAtEnd": // output ends a while before the process reports failure
		io.Copy(io.Discard, os.Stdin)
		fmt.Print("AUDIO")
		fmt.Fprintln(os.Stderr, "sox FAIL: disk on fire")
		os.Stdout.Close()
		time.Sleep(200 * time.Millisecond)
		os.Exit(2)
	case "failAtStart": // never reads its input
		fmt.Fprintln(os.Stderr, "sox FAIL: bad option")
		os.Exit(2)
	case "endless": // writes until killed
		for {
			if _, err := os.Stdout.Write(make([]byte, 4096)); err != nil {
				os.Exit(0)
			}
		}
	}
}

func start(t *testing.T, mode string, output io.Writer) *EncoderAdapter {
	t.Helper()
	t.Setenv("FAKE_SOX", mode)
	exe, err := os.Executable()
	if err != nil {
		t.Fatal(err)
	}
	e := &EncoderAdapter{SampleRate: 44100, NumChannels: 2, BitDepth: 24, TargetFormat: "flac",
		AdapterType: "sox", AdapterPath: exe, Output: output}
	if err := e.StartEncoder(); err != nil {
		t.Fatal(err)
	}
	t.Cleanup(e.Kill)
	return e
}

var block = [][]float64{make([]float64, 4096), make([]float64, 4096)}

// feed keeps sending audio until the encoder reports an error.
func feed(t *testing.T, e *EncoderAdapter) error {
	t.Helper()
	for deadline := time.Now().Add(20 * time.Second); time.Now().Before(deadline); {
		if _, err := e.EncodeData(block); err != nil {
			return err
		}
	}
	t.Fatal("no error reported")
	return nil
}

func TestStderrStaysOutOfAudio(t *testing.T) {
	var out bytes.Buffer
	e := start(t, "ok", &out)
	if _, err := e.EncodeData(block); err != nil {
		t.Fatal(err)
	}
	if err := e.Finish(); err != nil {
		t.Errorf("a warning must not count as a failure: %v", err)
	}
	if out.String() != "AUDIO" {
		t.Errorf("output is %q, want only the audio", out.String())
	}
}

func TestFailureAtEndIsReported(t *testing.T) {
	var out bytes.Buffer
	e := start(t, "failAtEnd", &out)
	if _, err := e.EncodeData(block); err != nil {
		t.Fatal(err)
	}
	err := e.Finish()
	if err == nil || !strings.Contains(err.Error(), "disk on fire") || !strings.Contains(err.Error(), "exit status 2") {
		t.Errorf("got error %v, want the exit code and sox's message", err)
	}
	if out.String() != "AUDIO" {
		t.Errorf("output is %q, want only the audio", out.String())
	}
}

func TestFailureWhileEncodingIsReported(t *testing.T) {
	var out bytes.Buffer
	err := feed(t, start(t, "failAtStart", &out))
	if !strings.Contains(err.Error(), "bad option") {
		t.Errorf("got error %v, want sox's message", err)
	}
	if out.Len() != 0 {
		t.Errorf("output is %q, want nothing", out.String())
	}
}

type closedOutput struct{}

func (closedOutput) Write([]byte) (int, error) { return 0, io.ErrClosedPipe }

// The player going away must still look like a closed pipe, not a sox failure.
func TestClosedOutputIsNotASoxFailure(t *testing.T) {
	err := feed(t, start(t, "endless", closedOutput{}))
	if !errors.Is(err, io.ErrClosedPipe) {
		t.Errorf("got error %v, want a closed pipe", err)
	}
}

func TestLameSampleRates(t *testing.T) {
	for _, c := range []struct {
		input, playerMax int
		inputArg         string
		output           int
	}{
		{44100, 0, "44.100", 44100},
		{48000, 0, "48.000", 48000},
		{88200, 0, "88.200", 44100},
		{96000, 0, "96.000", 48000},
		{176400, 192000, "176.400", 44100},
		{192000, 192000, "192.000", 48000},
		{352800, 0, "352800", 44100}, // above 192 LAME reads the value as Hz
		{384000, 0, "384000", 48000},
		{96000, 44100, "96.000", 44100}, // player cannot do 48 kHz
		{22050, 0, "22.050", 44100},
		{32000, 0, "32.000", 48000},
	} {
		e := &EncoderAdapter{SampleRate: c.input, PlayerMaxSampleRate: c.playerMax, NumChannels: 2}
		args := " " + strings.Join(e.buildLameArgs(), " ") + " "
		if !strings.Contains(args, " -s "+c.inputArg+" ") {
			t.Errorf("%d Hz: want -s %s in%s", c.input, c.inputArg, args)
		}
		resample := fmt.Sprintf(" --resample %.3f ", float64(c.output)/1000)
		if want := c.input != c.output; strings.Contains(args, resample) != want || strings.Contains(args, "--resample") != want {
			t.Errorf("%d Hz (player max %d): want output %d in%s", c.input, c.playerMax, c.output, args)
		}
		if e.SampleRate != c.output {
			t.Errorf("%d Hz: SampleRate is %d after building, want %d", c.input, e.SampleRate, c.output)
		}
	}
}

// Level 0 gives the plainest FLAC, the same audio frames as flac -0.
func TestSoxFlacCompression(t *testing.T) {
	e := &EncoderAdapter{SampleRate: 96000, NumChannels: 2, BitDepth: 24, TargetFormat: "flac"}
	if args := strings.Join(e.buildSoxArgs(), " "); !strings.Contains(args, "-t flac --compression 0 -b 24 -") {
		t.Errorf("got %s", args)
	}
}

// Resampling is done before the encoder, so sox must never be asked to do it.
func TestSoxDoesNotResample(t *testing.T) {
	e := &EncoderAdapter{SampleRate: 192000, PlayerMaxSampleRate: 96000, NumChannels: 2, BitDepth: 24, TargetFormat: "flac"}
	if args := e.buildSoxArgs(); args[len(args)-1] != "-" || e.SampleRate != 192000 {
		t.Errorf("rate %d after building, got %s", e.SampleRate, strings.Join(args, " "))
	}
}
