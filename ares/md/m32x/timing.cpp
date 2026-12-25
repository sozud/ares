//Sources: [HW] Sega 32X Hardware Manual p. 74, 77, 78; [HI] Sega 32X H/W Information p. 1, 3;
//[TB] 32X Technical Bulletin 32; [SH] Hitachi SH7604 Hardware Manual 7.5, 7.9, 7.10, 7.11, 9.3, 10.3.

auto M32X::Timing::option(string name, string value) -> bool {
  if(name == "enabled") { enabled = value.integer(); return true; }
  if(name == "profile") { profile = value.integer(); return true; }
  #define P(x) if(name == #x) { p.x = value.integer(); return true; }
  P(rom) P(romHold) P(rom68k) P(fbRead) P(fbWrite) P(fbFull) P(fifo) P(fifoDrain) P(vdpReg) P(palette) P(sysReg) P(bootRom)
  P(sdramFlat) P(arbIdle) P(arbBusy) P(arbBack) P(refresh) P(refreshLength) P(dmaGap) P(ioPosted)
  #undef P
  return false;
}

auto M32X::Timing::power() -> void {
  for(auto& q : port) { q.posted = q.dividing = q.dmaTime = q.dmaBegan = 0; q.dmaChannel = -1; q.dmaStep = 0; }
  free = 0; owner = 0; locked = ownerDma = lastRead = false; open[0] = open[1] = false;
  nextRefresh = p.refresh; fifoTime = 0; fifoDebt = 0; romBusy68k = romBusySh2 = 0;
  resetCounters();
}

auto M32X::Timing::resetCounters() -> void {
  for(auto& q : port) {
    for(auto& c : q.cost) c = 0;
    for(auto& c : q.count) c = 0;
    for(auto page : q.pages) std::free(page);
    q.pages.clear();
  }
  rom68kReads = rom68kWaits = 0;
  flips.clear();
}

//the bus is free (or will be at a known time): when can SH-2 `id` start?
auto M32X::Timing::begin(u32 id, u64 now) -> u64 {
  u64 start = max(now, free);
  if(id == 1) {
    //slave: asks for the bus every time, and the master closes the SDRAM's rows before it lets go [SH 7.10]
    start = now >= free ? now + p.arbIdle : max(now + p.arbIdle, free + p.arbBusy);
    if(!p.sdramFlat && (open[0] || open[1])) start += 1;
    open[0] = open[1] = false;
  } else if(owner == 1) {
    start = max(start, free + p.arbBack);
  }
  //refresh, by the master, whenever it is due and nobody is on the bus [SH 7.5.7]
  while(p.refresh && nextRefresh <= start) {
    u64 done = max(nextRefresh, free) + p.refreshLength;
    if(done > start) start = done;
    open[0] = open[1] = false;
    nextRefresh += p.refresh;
  }
  return start;
}

//clocks on the bus. The cartridge isn't handled here, see romWord()
auto M32X::Timing::length(u32 id, u64 start, u32 address, u32 words, bool write) -> u32 {
  if(address >= 0x0600'0000) {
    if(p.sdramFlat) return write ? 2 * words : 12;
    u32 bank = address >> 17 & 1, line = address >> 9 & 255;  //table 7.4, MCR as the boot ROM sets it
    u32 extra = !open[bank] ? 1 : row[bank] != line ? 2 : 0;  //Tr, or Tp and Tr
    open[bank] = true;
    row[bank] = line;
    return write ? extra + words : extra + 10;                //Tc for each word; or Tc, Tw, Td1..8
  }
  u32 drain = 0;
  if(p.fifoDrain && fifoDebt > (s64)(start - fifoTime)) drain = fifoDebt - (start - fifoTime);  //[HW, Supplement 1 p. 4]
  if(address >= 0x0400'0000) {
    if(!write) return drain + p.fbRead * words;
    u32 total = 0;
    s64 room = p.fbFull - p.fbWrite;
    fifoDebt = max((s64)0, fifoDebt - (s64)(start - fifoTime));
    for(u32 w : range(words)) {
      total += p.fbWrite;
      fifoDebt += room;
      if(fifoDebt > p.fifo * room) { total += fifoDebt - p.fifo * room; fifoDebt = p.fifo * room; }
    }
    fifoTime = start + total;
    return total;
  }
  if(address >= 0x0200'0000) return p.rom * words;
  if(address < 0x4000) return p.bootRom * words;
  if(address < 0x4100) return p.sysReg * words;
  if(address < 0x4200) return drain + p.vdpReg * words;
  return drain + p.palette * words;
}

auto M32X::Timing::finish(u32 id, u64 end, u32 address, bool write) -> void {
  free = end;
  owner = id;
  lastRead = !write;
  if(id == 1 && address >= 0x0600'0000 && !p.sdramFlat) { free += 1; open[0] = open[1] = false; }  //precharge, then release
}

//one word from the cartridge, which the 68000 may be using; `now` must be the running thread's time
auto M32X::Timing::romWord(u64 now) -> u64 {
  u64 start = max(now, romBusy68k);
  romBusySh2 = start + p.rom;
  return romBusySh2;
}

//the 68000 reads the cartridge: whoever comes second waits [HW p. 74]
auto M32X::Timing::rom68kRead() -> void {
  if(!enabled || !cpu.active()) return;
  auto time = [&] { return m32x.shm.timed.now + (s64)(cpu.clock() - m32x.shm.clock()) / (s64)m32x.shm.scalar(); };
  cpu.synchronize(m32x.shm, m32x.shs);
  s32 waited = 0;
  while(romBusySh2 > time() && waited < p.rom68k) { cpu.wait(1); cpu.synchronize(m32x.shm, m32x.shs); waited++; }
  romBusy68k = time() + p.romHold;
  rom68kReads++;
  rom68kWaits += waited;
}

//SH7604: the CPU's side

auto M32X::SH7604::id() const -> u32 { return this == &m32x.shs; }

auto M32X::SH7604::stall(u32 clocks, u32 cost) -> void {
  if(!clocks) return;
  auto& t = m32x.timing;
  auto& q = t.port[id()];
  q.cost[cost] += clocks;
  if(t.profile) {
    //code runs from SDRAM (page 0..), from the cache as memory, or from the cartridge
    u32 pc = timed.pc, key = ~0;
    u32 at = pc & 0x1fff'ffff;
    if(pc >> 29 == Area::Data) key = 0x40000 + (pc & 0xfff);
    else if(at >= 0x0600'0000) key = at & 0x3ffff;
    else if(at >= 0x0200'0000) key = 0x41000 + (at & 0x3fffff);
    if(key != ~0) {
      u32 page = key >> 12;
      if(q.pages.size() <= page) q.pages.resize(page + 1);
      if(!q.pages[page]) q.pages[page] = (u32*)calloc(2048 * Cost::Size, 4);
      q.pages[page][(key >> 1 & 2047) * Cost::Size + cost] += clocks;
    }
  }
  step(clocks);
}

//wait until nobody holds the bus for a transfer in several steps, and everyone else has got as far as we have
auto M32X::SH7604::busSettle() -> void {
  auto& t = m32x.timing;
  auto& other = id() ? m32x.shm : m32x.shs;
  Thread::synchronize(other);
  dmaRun();
  while(t.locked && !(timed.holding && !t.ownerDma && t.owner == (s32)id())) {
    u32 clocks = t.free > timed.now ? t.free - timed.now : 1;
    stall(clocks, t.owner == (s32)id() ? Cost::OwnDma : Cost::OtherCpu);
    Thread::synchronize(other);
    dmaRun();
  }
}

//splits the wait before a transfer into whom it was for
auto M32X::SH7604::busWait(u64 start, u64 free, s32 owner, bool dma) -> void {
  if(start <= timed.now) return;
  if(free > timed.now) {
    u32 clocks = min(start, free) - timed.now;
    stall(clocks, owner != (s32)id() ? Cost::OtherCpu : dma ? Cost::OwnDma : timed.now < m32x.timing.port[id()].posted ? m32x.timing.port[id()].postedCost : Cost::Arbitrate);
  }
  if(start > timed.now) stall(start - timed.now, Cost::Arbitrate);  //handing over the bus, and refresh
}

auto M32X::SH7604::timedRead(u32 address, u32 words) -> void {
  auto& t = m32x.timing;
  if(!t.enabled || timed.quiet) return;
  auto& q = t.port[id()];
  using C = Timing::Count;
  bool rom = address >= 0x0200'0000 && address < 0x0400'0000;
  u32 cost, count;
  if(address >= 0x0600'0000) {
    cost  = timed.fetching ? (words == 8 ? Cost::FillCodeSdram : Cost::FetchSdram) : (words == 8 ? Cost::FillDataSdram : Cost::ReadSdram);
    count = timed.fetching ? (words == 8 ? C::FillCodeSdram : C::FetchSdram) : (words == 8 ? C::FillDataSdram : C::ReadSdram);
  } else if(rom) {
    cost  = timed.fetching ? (words == 8 ? Cost::FillCodeRom : Cost::FetchRom) : (words == 8 ? Cost::FillDataRom : Cost::ReadRom);
    count = timed.fetching ? (words == 8 ? C::FillCodeRom : C::FetchRom) : (words == 8 ? C::FillDataRom : C::ReadRom);
  } else if(address >= 0x0400'0000) { cost = Cost::ReadFb; count = C::ReadFb; }
  else { cost = Cost::Io; count = C::ReadIo; Thread::synchronize(cpu); }
  q.count[count]++;

  busSettle();
  u64 free = t.free; s32 owner = t.owner; bool dma = t.ownerDma;
  u64 start = t.begin(id(), timed.now);
  t.ownerDma = false;
  if(rom) {
    //word by word, so that the 68000 can come between
    t.locked = true;
    t.owner = id();
    t.free = start + t.p.rom * words;
    busWait(start, free, owner, dma);
    for(u32 w : range(words)) {
      Thread::synchronize(cpu);
      u64 end = t.romWord(timed.now);
      u32 clocks = end - timed.now;
      t.free = end + t.p.rom * (words - 1 - w);
      stall(clocks - t.p.rom, Cost::Rom68k);
      stall(t.p.rom, cost);
    }
    t.locked = false;
    t.finish(id(), timed.now, address, false);
    return;
  }
  u64 end = start + t.length(id(), start, address, words, false);
  t.finish(id(), end, address, false);
  if(timed.holding) t.locked = true;
  busWait(start, free, owner, dma);
  stall(end - timed.now, cost);
}

auto M32X::SH7604::timedWrite(u32 address, u32 words) -> void {
  auto& t = m32x.timing;
  if(!t.enabled || timed.quiet) return;
  auto& q = t.port[id()];
  using C = Timing::Count;
  u32 cost = address >= 0x0600'0000 ? Cost::WriteSdram : address >= 0x0400'0000 ? Cost::WriteFb : Cost::Io;
  q.count[cost == Cost::WriteSdram ? C::WriteSdram : cost == Cost::WriteFb ? C::WriteFb : C::WriteIo] += cost == Cost::Io ? 1 : words;
  if(cost == Cost::Io) Thread::synchronize(cpu);

  busSettle();
  //one write waits in the bus controller while the CPU goes on; a second one has to wait for it [SH 7.11.2]
  if(q.posted > timed.now) stall(q.posted - timed.now, q.postedCost);
  busSettle();
  bool turn = t.lastRead && t.free >= timed.now;                    //one idle clock from read to write [SH 7.9]
  u64 start = t.begin(id(), timed.now);
  if(turn && start == t.free) start++;
  u64 end = start + t.length(id(), start, address, words, true);
  t.finish(id(), end, address, true);
  t.ownerDma = false;
  q.posted = end;
  q.postedCost = cost;
}

auto M32X::SH7604::release() -> void { if(!m32x.timing.ownerDma && m32x.timing.owner == (s32)id()) m32x.timing.locked = false; }

//registers on the SH-2 itself: they wait for the bus as well [TB 32]
auto M32X::SH7604::timedRegister(u32 address, bool write) -> void {
  auto& t = m32x.timing;
  if(!t.enabled || timed.quiet) return;
  auto& q = t.port[id()];
  q.count[Timing::Count::OnChip]++;
  u32 at = address & 0xffff, clocks = 3;                             //DMAC, DIVU, UBC, BSC
  if(at < 0xff00) clocks = at < 0xfe60 || (at >= 0xfe80 && at < 0xfe90) ? 11 : 4;  //FRT, WDT, SCI; INTC, CCR
  busSettle();
  u64 ready = max(t.free, q.posted);
  if(ready > timed.now) stall(ready - timed.now, t.owner != (s32)id() && t.free > timed.now ? Cost::OtherCpu : t.ownerDma ? Cost::OwnDma : q.postedCost);
  if(at >= 0xff00 && at < 0xff20) {
    if(q.dividing > timed.now) stall(q.dividing - timed.now, Cost::Divide);
    if(write && ((at & ~3) == 0xff04 || (at & ~3) == 0xff14)) q.dividing = timed.now + 39;  //[SH 10.3]
  }
  if(write && t.p.ioPosted) { q.posted = timed.now + clocks; q.postedCost = Cost::OnChip; }
  else stall(clocks - 1, Cost::OnChip);
  //no DMA from here to the access itself: a unit is done with the settings it started with, or not started
}

//The DMA unit runs beside the CPU: whatever it should have done by now is done here, one bus access at a time.
//In burst mode it keeps the bus until the end, in cycle-steal mode it lets go after each unit [SH 9.3.4]
auto M32X::SH7604::dmaRun() -> void {
  auto& t = m32x.timing;
  auto& q = t.port[id()];
  if(q.dmaChannel < 0 && !(dmac.dmaor.dme && ((dmac.chcr[0].de && !dmac.chcr[0].te) || (dmac.chcr[1].de && !dmac.chcr[1].te)))) return;
  while(true) {
    if(q.dmaChannel < 0) {
      s32 c = -1;
      for(u32 n : range(2)) {
        if(dmac.chcr[n].de && !dmac.chcr[n].te && dmac.dmaor.dme && !dmac.dmaor.nmif && !dmac.dmaor.ae) {
          if(dmac.chcr[n].ar || (dmac.drcr[n] == 0 && dmac.dreq[n])) { c = n; break; }
        }
      }
      bool mine = t.locked && t.ownerDma && t.owner == (s32)id();
      if(c < 0) { if(mine) t.locked = false; return; }  //nothing asked for
      if(t.locked && !mine) return;                     //the bus is taken: try again later
      if(!mine) {
        if(q.dmaTime > timed.now) return;
        q.dmaTime = t.begin(id(), timed.now);
      }
      t.locked = true; t.owner = id(); t.ownerDma = true;
      t.free = q.dmaTime;
      q.dmaChannel = c;
      q.dmaStep = 0;
      q.count[Timing::Count::DmaUnits]++;
    }
    u32 c = q.dmaChannel;
    u32 ts = dmac.chcr[c].ts;
    u32 words = ts == 3 ? 8 : ts == 2 ? 2 : 1;
    if(q.dmaTime > timed.now) { t.free = q.dmaTime; return; }
    u32 from = dmac.sar[c] & 0x1fff'ffff, to = dmac.dar[c] & 0x1fff'ffff;
    bool rom = from >= 0x0200'0000 && from < 0x0400'0000;
    if(q.dmaStep < words) {
      if(rom) {
        Thread::synchronize(cpu);
        q.dmaTime = t.romWord(q.dmaTime);
        q.dmaStep++;
      } else {
        q.dmaTime += t.length(id(), q.dmaTime, from, words, false);
        q.dmaStep = words;
      }
      t.lastRead = true;
      t.free = q.dmaTime;
      continue;
    }
    //the write, then the data itself
    q.dmaTime += (t.lastRead ? 1 : 0) + t.length(id(), q.dmaTime + 1, to, words, true);
    t.free = q.dmaTime;
    t.lastRead = false;
    if(!dmac.chcr[c].de || dmac.chcr[c].te || !dmac.dmaor.dme) { q.dmaChannel = -1; t.locked = false; return; }  //switched off meanwhile
    timed.quiet++;
    dmac.transfer(c);
    timed.quiet--;
    q.dmaChannel = -1;
    if(c == 1 && !dmac.chcr[1].ar) dmac.dreq[1] = 0;
    bool burst = dmac.chcr[c].tb;
    if(!burst || dmac.chcr[c].te) {
      t.locked = false;
      t.finish(id(), q.dmaTime, to, true);
      q.dmaTime += t.p.dmaGap;
      if(dmac.chcr[c].te) return;
    }
  }
}
