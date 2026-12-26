// RP2350: the block that tells the boot ROM what the image is ("IMAGE_DEF",
// datasheet section 5.9.5.1), somewhere in its first 4 KB: a Secure Arm
// executable, with its vector table at the start.
#include <cstdint>

extern "C"
  [[gnu::used,
    gnu::section(".image_def")]] constexpr std::uint32_t _boot_block[] = {
    0xFFFF'DED3, // block start
    0x1021'0142, // IMAGE_TYPE, one word: executable, Secure, Arm, RP2350
    0x0000'01FF, // the last item: one word of items before it
    0x0000'0000, // the next block: this one, the only one
    0xAB12'3579, // block end
};
