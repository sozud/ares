  //timing.cpp: what each access costs, and the one external bus that both SH-2s, their DMA units and the
  //refresh share. Times are counted in SH-2 clocks (23 MHz). Off by default: then everything is as in ares
  struct Timing {
    bool enabled = false;

    //adjustable, see parameters() for the names and emu/README.md for where each number is from
    struct Parameters {
      s32 rom       = 8;     //a word from the cartridge: 2 + 6 waits
      s32 romHold   = 9;     //how long a 68000 access keeps the SH-2 off the cartridge, at most
      s32 rom68k    = 5;     //68000 clocks it waits for the SH-2 at most
      s32 fbRead    = 7;     //a word from the frame buffer: 2 + 5 waits
      s32 fbWrite   = 3;     //a word to the frame buffer with room in the FIFO: 2 + 1 wait
      s32 fbFull    = 5;     //the same with the FIFO full: 2 + 3 waits
      s32 fifo      = 4;     //words in the FIFO
      s32 fifoDrain = 1;     //1: a read, or any access to the VDP's registers and palette, waits until the FIFO is empty
      s32 vdpReg    = 7;     //2 + 5 waits
      s32 palette   = 7;     //2 + 5 waits
      s32 sysReg    = 3;     //2 + 1 wait
      s32 bootRom   = 3;     //2 + 1 wait
      s32 sdramFlat = 0;     //1: always 12 a burst and 2 a word written, as Sega's manual has it; 0: by rows
      s32 arbIdle   = 3;     //the slave asks for a free bus
      s32 arbBusy   = 2;     //the slave gets the bus when the master is done
      s32 arbBack   = 2;     //the master gets it back
      s32 refresh   = 360;   //(RTCOR 89 + 1) * 4
      s32 refreshLength = 7; //Tp, Trr, TRAS + 2
      s32 dmaGap    = 1;     //between two units in cycle-steal mode
      s32 ioPosted  = 1;     //the CPU goes on while an on-chip register is written
    } p;

    struct Count { enum : u32 {
      FillCodeSdram, FillCodeRom, FillDataSdram, FillDataRom,
      ReadSdram, ReadRom, ReadFb, ReadIo, FetchSdram, FetchRom,
      WriteSdram, WriteFb, WriteIo, OnChip, DmaUnits, Instructions, Size
    };};

    struct Port {  //one for each SH-2
      u64 posted = 0;         //its write buffer is busy until then
      u32 postedCost = 0;     //what to call a wait for it
      u64 dividing = 0;
      s32 dmaChannel = -1;    //DMA unit under way
      u32 dmaStep = 0;
      u64 dmaTime = 0;
      u64 dmaBegan = 0;
      u64 cost[SH2::Cost::Size] = {};
      u64 count[Count::Size] = {};
      std::vector<u32*> pages; //by address: cost per halfword of code, 4 KB of code to a page
    } port[2];

    //the bus
    u64  free = 0;
    s32  owner = 0;
    bool locked = false;      //a transfer in several steps holds it
    bool ownerDma = false;
    bool lastRead = false;
    bool open[2] = {};
    u32  row[2] = {};
    u64  nextRefresh = 0;
    u64  fifoTime = 0;
    s64  fifoDebt = 0;
    u64  romBusy68k = 0;
    u64  romBusySh2 = 0;
    u64  rom68kReads = 0;
    u64  rom68kWaits = 0;
    bool profile = false;
    std::vector<u64> flips;   //when the frame buffers were swapped

    auto option(string name, string value) -> bool;
    auto power() -> void;
    auto resetCounters() -> void;
    auto begin(u32 id, u64 now) -> u64;
    auto length(u32 id, u64 start, u32 address, u32 words, bool write) -> u32;
    auto finish(u32 id, u64 end, u32 address, bool write) -> void;
    auto romWord(u64 now) -> u64;
    auto rom68kRead() -> void;
  } timing;
