//Timed interpreter: the SH-2's pipeline as described in Hitachi's SH7600 Programming Manual, section 8.
//Only used while timed.on is set; what the bus costs is decided by the system (virtual functions below).

auto SH2::Timed::build() -> void {
  if(info[0x0009].cycles) return;
  for(u32 op : range(65536)) {
    Info& f = info[op];
    f = {};
    f.cycles = 1;
    u32 n = op >> 8 & 15, m = op >> 4 & 15, lo = op & 15, by = op & 255;
    u32 N = 1 << n, M = 1 << m, R0 = 1;
    enum : u32 { Return = 1 << 16 };
    auto ma = [&](u32 count) { f.ma = count; };
    switch(op >> 12) {
    case 0x0:
      if(lo >= 4 && lo <= 6) { f.src = N | M | R0; ma(1); }                     //MOV Rm,@(R0,Rn)
      else if(lo == 7) { f.src = N | M; ma(2); f.mul = MulLong; f.cycles = 2; } //MUL.L
      else if(lo >= 12 && lo <= 14) { f.src = M | R0; f.load = N; ma(1); }      //MOV @(R0,Rm),Rn
      else if(lo == 15) { f.src = N | M; ma(2); f.mul = MacLong; f.cycles = 2; }
      else if(by == 0x03 || by == 0x23) { f.src = N; f.cycles = 2; f.jump = 1; }  //BSRF, BRAF
      else if(by == 0x0a || by == 0x1a) { f.load = N; ma(1); f.mul = MulAccess; } //STS MACx,Rn
      else if(by == 0x2a) f.src = Return;
      else if(op == 0x0028) { ma(1); f.mul = MulAccess; }                       //CLRMAC
      else if(op == 0x000b) { f.src = Return; f.cycles = 2; f.jump = 1; }           //RTS
      else if(op == 0x002b) { f.src = 1 << 15; f.cycles = 4; f.jump = 1; }      //RTE
      else if(op == 0x001b) { f.cycles = 3; f.sleep = 1; }
      break;
    case 0x1: f.src = N | M; ma(1); break;
    case 0x2:
      f.src = N | M;
      if(lo <= 2 || (lo >= 4 && lo <= 6)) ma(1);
      if(lo == 14 || lo == 15) { ma(1); f.mul = MulWord; }
      break;
    case 0x3:
      f.src = N | M;
      if(lo == 5 || lo == 13) { ma(2); f.mul = MulLong; f.cycles = 2; }         //DMULx.L
      break;
    case 0x4:
      f.src = N;
      if(lo == 15) { f.src = N | M; ma(2); f.mul = MacWord; f.cycles = 2; }
      if(by == 0x0b || by == 0x2b) { f.cycles = 2; f.jump = 1; }                //JSR, JMP
      if(by == 0x1b) { f.cycles = 4; ma(1); }                                   //TAS
      if(by == 0x03 || by == 0x13 || by == 0x23) { f.cycles = 2; ma(1); }       //STC.L
      if(by == 0x07 || by == 0x17 || by == 0x27) { f.cycles = 3; ma(1); }       //LDC.L
      if(by == 0x02 || by == 0x12) { ma(1); f.mul = MulAccess; }                //STS.L MACx
      if(by == 0x06 || by == 0x16) { ma(1); f.mul = MulAccess; }                //LDS.L MACx
      if(by == 0x0a || by == 0x1a) { ma(1); f.mul = MulAccess; }                //LDS MACx
      if(by == 0x22) { f.src |= Return; ma(1); }                                    //STS.L PR
      if(by == 0x26) { f.load = Return; ma(1); }                                    //LDS.L PR
      break;
    case 0x5: f.src = M; f.load = N; ma(1); break;
    case 0x6: f.src = M; if(lo <= 2 || (lo >= 4 && lo <= 6)) { f.load = N; ma(1); } break;
    case 0x7: f.src = N; break;
    case 0x8:
      if(n == 0 || n == 1) { f.src = R0 | M; ma(1); }
      if(n == 4 || n == 5) { f.src = M; f.load = R0; ma(1); }
      if(n == 8) f.src = R0;
      if(n == 9)  f.branch = BranchTrue;
      if(n == 11) f.branch = BranchFalse;
      if(n == 13) f.branch = SlotTrue;
      if(n == 15) f.branch = SlotFalse;
      break;
    case 0x9: case 0xd: f.load = N; ma(1); break;
    case 0xa: case 0xb: f.cycles = 2; f.jump = 1; break;
    case 0xc:
      if(n <= 2) { f.src = R0; ma(1); }
      else if(n == 3) f.cycles = 8;                                             //TRAPA
      else if(n <= 6) { f.load = R0; ma(1); }
      else if(n >= 8 && n <= 11) f.src = R0;
      else if(n >= 12) { f.src = R0; f.cycles = 3; ma(1); }                     //TST.B, AND.B ...
      break;
    }
  }
}

SH2::Timed::Info SH2::Timed::info[65536];

auto SH2::instructionTimed() -> void {
  exceptionHandler();
  if(fetchError()) return stall(1, Cost::Execute);
  ID = 0;
  u32 pc = PC - 4;
  timed.pc = pc;

  //fetch: always a longword. From the cache it costs nothing extra; from outside it is a bus access
  u32 area = pc >> 29;
  bool cached = area == Area::Data || (area == Area::Cached && cache.enable);
  u16 opcode;
  timed.fetching = true;
  if(cached) {
    opcode = readWord(pc);
    timed.fetched = ~0;
  } else {
    if((pc & ~3) != timed.fetched) {
      timedRead(pc & 0x1fff'fffc, 2);
      timed.fetched = pc & ~3;
    }
    timed.quiet++;
    opcode = busReadWord(pc & 0x1fff'fffe);
    timed.quiet--;
  }
  timed.fetching = false;
  instructionPrologue(opcode);

  auto& f = Timed::info[opcode];
  bool taken = (f.branch == BranchTrue || f.branch == SlotTrue) ? SR.T : (f.branch == BranchFalse || f.branch == SlotFalse) ? !SR.T : false;

  //a memory stage and an instruction fetch in the same slot (8.4). The slot after a delayed branch fetches nothing
  if(timed.contend) {
    timed.contend = false;
    bool slot = f.jump || (taken && f.branch >= SlotTrue);
    if(!slot) stall(1, Cost::Pipeline);
  }
  //the result of a load is there one instruction later (8.5)
  if(timed.loaded & f.src) stall(1, Cost::Pipeline);
  timed.loaded = f.load;

  //the multiplier (8.7.2)
  if(f.mul) {
    u64 start = timed.now + (f.ma == 2 ? 2 : 1);
    if(timed.multiplier > start) stall(timed.multiplier - start, Cost::Pipeline);
  }

  stall(f.cycles, f.sleep ? Cost::Sleep : Cost::Execute);
  timed.instructions++;
  if(f.mul == MulWord) timed.multiplier = timed.now + 2;
  if(f.mul == MulLong || f.mul == MacLong) timed.multiplier = timed.now + 4;
  if(f.mul == MacWord) timed.multiplier = timed.now + 2;

  bool slot = PPM == Branch::Take;  //this instruction sits in a delay slot; PPC is its branch's target
  u32 target = PPC;
  execute(opcode);
  if(taken) stall(f.branch >= SlotTrue ? 1 : 2, Cost::Execute);

  if(f.ma && cached) {
    if(f.ma == 2) timed.contend = true;
    else if(slot) timed.contend = !(target & 2);
    else timed.contend = pc & 2;
  }
  if(PPM == Branch::Take) timed.fetched = ~0;
  instructionEpilogue();
  if(unlikely(exceptions)) exceptionHandler();  //before any interrupt
}
