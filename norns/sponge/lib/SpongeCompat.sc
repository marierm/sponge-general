// The few methods this project and mmExtensions use from quarks, so that the
// quarks don't need to be installed on norns. Only deployed to norns: on a
// computer, the quarks provide these (see setup.scd).
//
// Same behaviour as:
//   MathLib:   SequenceableCollection:wmean, :stdDev (and :variance)
//   wslib:     Color:hue, Color:hue_
//   ddwCommon: Object:isSymbol
//   Ctk:       keynum, noteOctave and note on Symbol, String, SimpleNumber
//              and SequenceableCollection ("en1".keynum == 28, C4 = 60)

+ SequenceableCollection {
	wmean { |weights|
		^this.sum { |val, index| val * weights[index] } / weights.sum;
	}
	variance { |mean|
		mean = mean ?? { this.mean };
		^(this.sum { |el| (el - mean).abs.squared } / (this.size - 1).max(1))
	}
	stdDev { |mean| ^this.variance(mean).sqrt }

	keynum { ^this.collect(_.keynum) }
	noteOctave { ^this.collect(_.noteOctave) }
	note { ^this.collect(_.note) }
}

+ Color {
	hue { ^this.asHSV[0].max(0).min(1) }
	hue_ { |newHue|
		var hsv = this.asHSV.max(0).min(1);
		var tempColor = Color.hsv(newHue, hsv[1], hsv[2]);
		red = tempColor.red;
		green = tempColor.green;
		blue = tempColor.blue;
	}
}

+ Object { isSymbol { ^false } }
+ Symbol {
	isSymbol { ^true }
	keynum { ^this.asString.keynum }
	noteOctave { ^this.asString.noteOctave }
}

+ String {
	// Note names: letter, accidental (n, s, f, ss, ff, qs, qf), octave.
	// e.g. "en1" = 28, "fs3" = 54, "bf2" = 46.
	keynum {
		var letters = (c: 0, d: 2, e: 4, f: 5, g: 7, a: 9, b: 11);
		var accidentals = (n: 0, s: 1, f: -1, ss: 2, ff: -2, qs: 0.5, qf: -0.5);
		var octaveIndex, pc, acc;
		octaveIndex = this.drop(1).detectIndex({ |c| c.isDecDigit or: { c == $- } });
		octaveIndex.isNil.if({ ^nil });
		octaveIndex = octaveIndex + 1;
		pc = letters[this[0].toLower.asSymbol];
		acc = accidentals[this.copyRange(1, octaveIndex - 1).asSymbol] ? 0;
		^pc + acc + ((this.copyToEnd(octaveIndex).asInteger + 1) * 12)
	}
	noteOctave { ^this.keynum.noteOctave }
}

+ SimpleNumber {
	noteOctave { ^(this.round(1.0) / 12).floor - 1 }
	note {
		var names = #["cn", "cs", "dn", "ef", "en", "fn", "fs", "gn", "af", "an", "bf", "bn"];
		var k = this.round(1.0).asInteger;
		^names[k % 12] ++ k.noteOctave
	}
}
