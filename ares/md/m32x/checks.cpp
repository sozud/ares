//Mistakes that go unnoticed here and may not on a real machine. Nothing in this file changes what a program sees, apart from the noise in memory at power on.

auto M32X::Checks::power() -> void {
  for(auto cpu : {&m32x.shm, &m32x.shs}) cpu->checking = enabled;
  if(enabled) { written.assign(256_KiB, 0); lowest[0] = lowest[1] = ~0u; }
  if(!seed) return;
  for(u32 n : range(m32x.sdram.size())) m32x.sdram[n] = noise();
  for(u32 n : range(m32x.vdp.dram.size())) m32x.vdp.dram[n] = noise();
}

//what a chip's memory holds at power on: 0, or with --noise anything
auto M32X::Checks::noise() -> u32 {
  if(!seed) return 0;
  if(!state) state = seed * 2654435761u | 1;
  state ^= state << 13; state ^= state >> 17; state ^= state << 5;
  return state >> 8;
}

auto M32X::Checks::report(const char* what, u32 id, u32 pc, u32 address, u32 value) -> void {
  auto& r = reports[{what, (u64)id << 32 | pc}];
  if(!r.count++) r = {what, id, pc, address, value, 1, frame};
}

//by the SH-2 that is running
auto M32X::Checks::sh2(const char* what, u32 address) -> void {
  if(!enabled) return;
  if(m32x.shm.active()) report(what, 0, m32x.shm.regs.PC - 4, address);
  if(m32x.shs.active()) report(what, 1, m32x.shs.regs.PC - 4, address);
}

auto M32X::SH7604::checkAccess(u32 address, u32 size, bool write, bool dma) -> void {
  u32 area = address >> 29, at = address & 0x1fff'ffff;
  auto& c = m32x.checks;
  if(!dma && regs.R[15] >= 0x0600'0000 && regs.R[15] <= 0x0604'0000) c.lowest[id()] = min(c.lowest[id()], (u32)regs.R[15]);
  if(area != Area::Cached && area != Area::Uncached) return;
  if(at >= 0x0600'0000 && at <= 0x0603'ffff) {
    at &= 0x3ffff;
    if(at + size > 0x40000) return;
    if(write) {
      //the boot program tests all of SDRAM and clears it (to 0x218), then copies the program there: clearing doesn't count, after a Reset nobody does it
      bool clearing = (u32)regs.PC - 4 < 0x21c;
      for(u32 n : range(size)) c.written[at + n] = !clearing;
      return;
    }
    if(!dma && (u32)regs.PC - 4 < 0x4000) return;  //its own test
    for(u32 n : range(size)) if(!c.written[at + n]) { c.report(dma ? "DMA reads SDRAM nobody has written" : "reads SDRAM nobody has written", id(), regs.PC - 4, address); break; }
    return;
  }
  if(at >= 0x0200'0000 && at <= 0x023f'ffff) { if(write) c.report("writes to the cartridge", id(), regs.PC - 4, address); return; }
  if(at >= 0x0400'0000 && at <= 0x0403'ffff) return;  //bus-internal.cpp
  if(at < 0x4000 || (at >= 0x4000 && at <= 0x43ff)) { if(write && at < 0x4000) c.report("writes to the boot ROM", id(), regs.PC - 4, address); return; }
  c.report(write ? "writes where nothing is" : "reads where nothing is", id(), regs.PC - 4, address);
}

//a cached copy that is older than what is in SDRAM: the other SH-2 or DMA has written there since
auto M32X::SH7604::checkCached(u32 address, u32 size, u32 data) -> void {
  u32 at = address & 0x1fff'ffff;
  if(at < 0x0600'0000 || at > 0x0603'ffff || (address & size - 1)) return;
  at &= 0x3ffff;
  u32 now = size == 4 ? m32x.sdram[at >> 1] << 16 | m32x.sdram[(at >> 1) + 1] : size == 2 ? (u32)m32x.sdram[at >> 1] : (u32)(m32x.sdram[at >> 1] >> (at & 1 ? 0 : 8) & 255);
  if(now != data) m32x.checks.report("reads an old copy from its cache", id(), regs.PC - 4, address, now);
}
