// The known sponges: name (from the print on its sleeve) -> end of its MAC
// address. The end of the MAC address is also in the name of the sponge's
// setup network (e.g. "sponge-B7F6"). SpongeDiscovery.list posts the MAC
// addresses of the sponges on the network.
//
// Loaded by main.scd: ~knownSponges = "sponges.scd".resolveRelative.load;
(
    rubik: "B7F6",  // F8:F0:05:F0:B7:F6
    zebra: "B2EC",  // F8:F0:05:F0:B2:EC
    brown: "BEEA"   // F8:F0:05:F0:BE:EA
)
