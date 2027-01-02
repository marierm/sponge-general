// RemoveBadValues: replaces nan/inf values with 0.
// From the wslib quark by Wouter Snoei (GPL). Only deployed to norns: on a
// computer, wslib provides it (see setup.scd).

RemoveBadValues {
	
	*ar { |in, post = 2|
		var res;
		res = in.asArray.collect({ |item, i|
			var good;
			good = BinaryOpUGen('==', CheckBadValues.ar(item, i, post), 0);
			Select.ar(good, [ DC.ar(0), item ]);
		});
		if( res.size > 1 ) {
			^res;
		} {
			^res[0];
		};
	}
	
	*kr { |in, post = 2|
		var res;
		res = in.asArray.collect({ |item, i|
			var good;
			good = BinaryOpUGen('==', CheckBadValues.kr(item, i, post), 0);
			Select.kr(good, [ DC.kr(0), item ]);
		});
		if( res.size > 1 ) {
			^res;
		} {
			^res[0];
		};
	}
	
}