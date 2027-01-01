// One-time setup: installs the SuperCollider dependencies of this project.
//
// Run it after cloning (with --recurse-submodules) and whenever the
// dependencies change. Place the cursor inside the parentheses and press
// Cmd+Enter (Ctrl+Enter on Linux/Windows). Then recompile the class library.
(
var mmExt = "mmExtensions".resolveRelative;
var oldCopy = Platform.userExtensionDir +/+ "mmExtensions";
var ok = true;

File.exists(mmExt +/+ "mmExtensions.quark").not.if({
	"The mmExtensions submodule is empty. Run: git submodule update --init".error;
	ok = false;
});

// A second copy of mmExtensions would define every class twice and the class
// library would not compile.
File.exists(oldCopy).if({
	("An old copy of mmExtensions is in the Extensions folder. Remove it first:\n"
		++ oldCopy).error;
	ok = false;
});

ok.if({
	// mmExtensions brings its own dependencies (see mmExtensions.quark).
	Quarks.install(mmExt);
	// Used directly by this project:
	//   Ctk:   Symbol:keynum, SimpleNumber:noteOctave
	//   wslib: PlayBufCF (looper)
	["Ctk", "wslib"].do({ |name| Quarks.install(name) });

	\FM7.asClass.isNil.if({
		("sc3-plugins not found (needed for FM7). Get them from "
			++ "https://supercollider.github.io/sc3-plugins/").warn;
	});

	"Setup done. Now recompile the class library (Language > Recompile Class Library).".postln;
});
)
