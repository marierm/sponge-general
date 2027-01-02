// Norns engine for the sponge: one sponge playing the FM voice, with its
// looper. It loads the same files as main.scd (prep/cSponge.scd, cLooper.scd,
// cFm.scd) and sponges.scd, deployed next to it by norns/deploy.sh.
//
// Command (from Lua):
//   engine.start_sponge(name)   a name from sponges.scd, e.g. "rubik"
// Sent to Lua (OSC, port 10111), the same messages as the stage display
// receives on a computer:
//   /sponge/ready <name>
//   /<name> <octave>
//   /<name>/looper/<n> <colour>
Engine_Sponge : CroneEngine {
	var env, previousTempo;

	alloc {
		var root = this.class.filenameSymbol.asString.dirname.dirname;
		// cSponge, cFm and cLooper use environment variables (~voices,
		// ~cLooper...), as in main.scd: they all live in this Environment.
		env = Environment.new;
		env.use({
			~root = root;
			~stageCtl = NetAddr("127.0.0.1", 10111);
			~knownSponges = (root +/+ "sponges.scd").load;
			~sponges = IdentityDictionary.new;
			~voices = IdentityDictionary.new;
			["cSponge", "cLooper", "cFm"].do({ |name|
				(root +/+ "prep" +/+ name ++ ".scd").load;
			});
		});
		// Same tempo as main.scd (used to quantize loops). TempoClock.default
		// is shared by all of sclang: free puts the previous tempo back.
		previousTempo = TempoClock.default.tempo;
		TempoClock.default.tempo_((64.midicps) / 2.pow(7));

		this.addCommand(\start_sponge, "s", { |msg|
			this.startSponge(msg[1].asSymbol);
		});
	}

	startSponge { |name|
		env.use({
			// A Routine created here runs in this Environment.
			Routine({
				var server = context.server;
				var j = ~sponges.size;
				case
				{ ~sponges[name].notNil } {
					("Sponge" + name + "is already started.").postln;
				}
				{
					~knownSponges[name].isNil.if({
						("Sponge" + name + "is not in sponges.scd: using the first sponge found.").warn;
					});
					~sponges.put(name, ~cSponge.value(~knownSponges[name], name, server));
					~sponges[name].prep;
					server.sync;
					1.wait;
					~sponges[name].sponge.hold_(true);
					~voices.put(name, List[]);
					~voices[name].add(
						~cFmManager.value(
							interpolatorPath: (~root +/+ "fm0*").pathMatch.sort.last,
							cSponge: ~sponges[name],
							notes: ([ \en1, \en2, \en3].keynum.mirror2.clump(3)).flat,
							chords: [
								[ \en1, \en2, \en3, \en3, \en2, \en1].keynum,
								[ \en1, \en2, \gn2, \dn3, \fs3, \bn3].keynum,
								[ \en1, \dn2, \fs2, \dn3, \fs3, \bn3].keynum,
								[ \en1, \cn2, \gn2, \dn3, \fs3, \bn3].keynum,
								[ \en1, \bn1, \an2, \dn3, \fs3, \bn3].keynum,
								[ \en1, \en2, \cn3, \dn3, \fs3, \bn3].keynum,
								[ \en1, \dn2, \gn2, \cn3, \fs3, \bn3].keynum,
								[ \en1, \cn2, \gn2, \bn2, \fs3, \bn3].keynum,
								[ \en1, \dn2, \fs2, \bn2, \en3, \an3].keynum,
								[ \bn0, \en2, \cn2, \dn3, \gn1, \fn2, \an2 ].keynum,
								[ \an1, \dn2, \en3, \gn2, \bn2, \cn3, \fn1 ].keynum,
								[ \en1, \dn1, \fn2, \cn2, \bn1, \gn3, \an2 ].keynum,
								[ \en1, \an2, \gn2, \dn3, \cn1, \fn2, \bn1 ].keynum,
								[ \cn1, \bn2, \an3, \fn1, \en1, \gn3, \dn2 ].keynum,
								[ \dn1, \fn2, \cn3, \an3, \gn2, \bn1, \en1 ].keynum,
								[ \cn1, \en3, \fn2, \an1, \bn1, \gn2, \dn3 ].keynum
							],
							outBus: context.out_b.index,
							fsrMuteThreshold: 0.85,
							fmId: j + 20,
							relTime: 0.2,
							server: server,
							withLoop: true,
							stageCtl: ~stageCtl,
							target: context.xg,
							// 8 loops of 30 s (about 90 MB): norns has 1 GB of RAM.
							looperNumLoops: 8,
							looperBufDur: 30
						)
					);
					server.sync;
					1.wait;
					~voices[name].do(_.prep);
					server.sync;
					1.wait;
					~sponges[name].sponge.hold_(false);
					(name ++ " ready.").postln;
					~stageCtl.sendMsg("/sponge/ready", name);
				};
			}).play;
		});
	}

	free {
		env.use({
			~voices.do({ |voices|
				voices.do({ |voice|
					voice.stopMe;
					voice.looper.notNil.if({ voice.looper.freeMe });
					voice.close;
				});
			});
			~sponges.do(_.close);
		});
		previousTempo.notNil.if({ TempoClock.default.tempo_(previousTempo) });
	}
}
