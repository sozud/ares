//Runs a 32X ROM without a window: pictures, memory and the SH-2s' clock counts go to files. See emu/README.md.
#include <mia/mia.hpp>
#include <md/md.hpp>
#include <mutex>
#include <chrono>

using namespace ares::MegaDrive;
unsigned long long soundclock; static FILE* slog_ = getenv("SOUNDLOG") ? fopen(getenv("SOUNDLOG"), "w") : nullptr;
void soundlog(int chip, int a, int d) { if(slog_) fprintf(slog_, "%llu %d %d %d\n", soundclock, chip, a, d); }
static FILE* pcm(const char* n) { auto e = getenv("SOUNDPCM"); return e ? fopen((std::string(e) + n).c_str(), "wb") : nullptr; }
static FILE *pwmpcm = pcm(".pwm"), *pwmraw = pcm(".raw"), *commlog = pcm(".comm"); static unsigned pwmcount, pwmovers;
void pwmsample(int v, int level) { pwmcount++; if(pwmraw) { u16 x = (v & 0xfff) | level << 12 | (pwmovers ? 0x8000 : 0); pwmovers = 0; fwrite(&x, 2, 1, pwmraw); } }
void pwmover() { pwmovers++; }
void commwrite(int reg, int value) { if(commlog) fprintf(commlog, "%u %d %d %llu\n", pwmcount, reg, value, soundclock); }
static FILE *fmpcm = pcm(".fm"), *psgpcm = pcm(".psg");
using Cost = ares::SH2::Cost;
static const char* costNames[] = {
  "execute", "pipeline", "fill-code-sdram", "fill-code-rom", "fill-data-sdram", "fill-data-rom", "fetch-sdram", "fetch-rom",
  "read-sdram", "read-rom", "read-fb", "write-sdram", "write-fb", "io", "on-chip", "divide", "other-cpu", "own-dma",
  "68000-on-rom", "arbitrate", "sleep",
};
static_assert(sizeof costNames / sizeof *costNames == Cost::Size);
static const char* countNames[] = {
  "fill-code-sdram", "fill-code-rom", "fill-data-sdram", "fill-data-rom", "read-sdram", "read-rom", "read-fb", "read-io",
  "fetch-sdram", "fetch-rom", "write-sdram", "write-fb", "write-io", "on-chip", "dma-units", "instructions",
};

struct Headless : ares::Platform {
  std::shared_ptr<mia::Pak> game, machine;
  ares::Node::System root;
  std::vector<u32> picture;
  u32 width = 0, height = 0;
  std::mutex lock;
  FILE* movie = nullptr;  //the screen of every frame, 24 bits a dot, one after another
  u32 movieFrames = 0;
  struct Press { string button; u32 from, to; };
  std::vector<Press> presses;
  u32 frame = 0;

  auto pak(ares::Node::Object node) -> std::shared_ptr<vfs::directory> override {
    if(node->name() == "Mega Drive") return machine->pak;
    if(node->name() == "Mega Drive Cartridge") return game->pak;
    return {};
  }
  auto audio(ares::Node::Audio::Stream stream) -> void override { f64 s[8]; while(stream->pending()) { u32 n = stream->read(s); FILE* f = stream->name() == "YM2612" ? fmpcm : stream->name() == "PSG" ? psgpcm : stream->name() == "PWM" ? pwmpcm : nullptr; if(f) for(u32 i = 0; i < n; i++) { float v = s[i]; fwrite(&v, 4, 1, f); } } }
  auto video(ares::Node::Video::Screen, const u32* data, u32 pitch, u32 w, u32 h) -> void override {
    std::lock_guard<std::mutex> guard(lock);
    width = w; height = h; picture.resize(w * h);
    for(u32 y : range(h)) memcpy(&picture[y * w], (const u8*)data + y * pitch, w * 4);
    if(movie) {  //called once for each frame, in order; every fourth column, as in shot()
      static std::vector<u8> line; line.resize(w / 4 * 3);
      if(!movieFrames++) fprintf(stderr, "video: %ux%u\n", w / 4, h);
      for(u32 y : range(h)) { for(u32 x : range(w / 4)) { u32 c = picture[y * w + x * 4]; line[x * 3] = c >> 16; line[x * 3 + 1] = c >> 8; line[x * 3 + 2] = c; } fwrite(line.data(), 1, line.size(), movie); }
    }
  }
  auto input(ares::Node::Input::Input node) -> void override {
    if(auto button = node->cast<ares::Node::Input::Button>()) {
      bool on = false;
      if(node->parent().lock() && node->parent().lock()->parent().lock() && node->parent().lock()->parent().lock()->name() == "Controller Port 1")
        for(auto& p : presses) if(p.button == node->name() && frame >= p.from && frame < p.to) on = true;
      button->setValue(on);
    }
  }
} headless;

static auto readMemory(u32 address) -> u16 {
  address &= 0x1ffffffe;
  if(address >= 0x06000000) return m32x.sdram[address >> 1 & 0x1ffff];
  if(address >= 0x04000000) return m32x.vdp.bbram[address >> 1 & 0xffff];
  if(address >= 0x4020 && address < 0x4030) return m32x.communication[address >> 1 & 7];
  return 0;
}

static auto shot(const char* path) -> void {  //every fourth column: the canvas has 1280 dots and borders to 320
  std::lock_guard<std::mutex> guard(headless.lock);
  FILE* f = fopen(path, "wb"); if(!f) return;
  u32 w = headless.width / 4, h = headless.height;
  fprintf(f, "P6\n%u %u\n255\n", w, h);
  for(u32 y : range(h)) for(u32 x : range(w)) { u32 c = headless.picture[y * headless.width + x * 4]; fputc(c >> 16, f); fputc(c >> 8, f); fputc(c, f); }
  fclose(f);
}

static auto frameBuffer(FILE* f) -> void {  //the shown frame buffer, 320x224 words of 15 bits, little endian
  for(u32 y : range(224)) {
    u16 at = m32x.vdp.fbram[y];
    for(u32 x : range(320)) {
      u16 c = m32x.vdp.latch.mode == 2 ? (u16)m32x.vdp.fbram[at + x & 0xffff]
            : (u16)m32x.vdp.cram[u8(m32x.vdp.fbram[at + (x >> 1) & 0xffff] >> (x & 1 ? 0 : 8))];
      fputc(c & 255, f); fputc(c >> 8, f);
    }
  }
}

static auto counters(const char* path, u32 frames) -> void {
  FILE* f = fopen(path, "w"); if(!f) return;
  auto& t = m32x.timing;
  fprintf(f, "{\n\"frames\": %u, \"clocks\": %llu,\n", frames, (unsigned long long)m32x.shm.timed.now);
  fprintf(f, "\"rom68k\": {\"reads\": %llu, \"waits\": %llu},\n\"flips\": [", (unsigned long long)t.rom68kReads, (unsigned long long)t.rom68kWaits);
  for(u32 n : range(t.flips.size())) fprintf(f, "%s%llu", n ? "," : "", (unsigned long long)t.flips[n]);
  fprintf(f, "],\n\"costs\": [");
  for(u32 n : range(+Cost::Size)) fprintf(f, "%s\"%s\"", n ? "," : "", costNames[n]);
  fprintf(f, "],\n\"cpu\": [\n");
  for(u32 c : range(2)) {
    auto& q = t.port[c];
    fprintf(f, "{\"cost\": {");
    for(u32 n : range(+Cost::Size)) fprintf(f, "%s\"%s\": %llu", n ? ", " : "", costNames[n], (unsigned long long)q.cost[n]);
    fprintf(f, "},\n \"count\": {");
    for(u32 n : range(+M32X::Timing::Count::Size)) fprintf(f, "%s\"%s\": %llu", n ? ", " : "", countNames[n], (unsigned long long)(n == M32X::Timing::Count::Instructions ? (c ? m32x.shs : m32x.shm).timed.instructions : q.count[n]));
    fprintf(f, "},\n \"code\": [");
    bool first = true;
    for(u32 p : range(q.pages.size())) if(q.pages[p]) for(u32 h : range(2048)) {
      auto* v = q.pages[p] + h * Cost::Size; u64 sum = 0; for(u32 n : range(+Cost::Size)) sum += v[n];
      if(!sum) continue;
      u32 key = p << 12 | h << 1, at = key < 0x40000 ? 0x06000000 + key : key < 0x41000 ? 0xc0000000 + key - 0x40000 : 0x02000000 + key - 0x41000;
      fprintf(f, "%s\n  [%u", first ? "" : ",", at); first = false;
      for(u32 n : range(+Cost::Size)) fprintf(f, ",%u", v[n]);
      fprintf(f, "]");
    }
    fprintf(f, "]}%s\n", c ? "" : ",");
  }
  fprintf(f, "]}\n"); fclose(f);
}

static auto usage() -> int {
  fprintf(stderr,
    "ares-headless ROM [--frames N] [--until ADDRESS=VALUE] [--fast] [--timed] [--set NAME=NUMBER] [--profile]\n"
    "  [--press BUTTON@FROM-TO] [--shot FILE.ppm@FRAME] [--fb FILE.raw] [--video FILE.raw] [--mem ADDRESS,BYTES,FILE] [--counters FILE.json]\n"
    "  [--from ADDRESS=VALUE | --from-frame N]   counting starts there\n"
    "  [--reset FRAME]   somebody presses Reset\n"
    "--timed: our clock counts (interpreter); --fast: ares's recompiler; neither: ares's interpreter with ares's own clock counts\n"
    "--fb: every picture shown, 320x224 words of 15 bits, one after another\n"
    "--checks: lists mistakes that ares forgives (md/m32x/checks.cpp); --noise N: memory is full of noise at power on, another for each N\n"
    "--video: the whole screen, every frame of the television, 24 bits a dot; its size is printed. SOUNDPCM=PREFIX beside it logs the sound (m32x/port/movie.py puts them together)\n");
  return 2;
}

static auto run(int argc, char** argv) -> int {
  if(argc < 2) return usage();
  ares::Memory::FixedAllocator::get();
  struct Shot { std::string file; u32 frame; };
  std::vector<Shot> shots;
  struct Memory { u32 at, size; std::string file; };
  std::vector<Memory> memories;
  u32 frames = 600, untilAt = 0, untilIs = 0, fromAt = 0, fromIs = 0, fromFrame = 0;
  u32 resetAt = ~0u;
  bool timed = false, fast = false, profile = false;
  const char *fb = nullptr, *json = nullptr;
  std::vector<std::pair<string, string>> sets;
  for(int i = 2; i < argc; i++) {
    std::string a = argv[i]; bool more = i + 1 < argc;
    if(a == "--timed") timed = true;
    else if(a == "--fast") fast = true;
    else if(a == "--profile") profile = true;
    else if(!more) return usage();
    else if(a == "--frames") frames = strtoul(argv[++i], 0, 0);
    else if(a == "--until" || a == "--from") { char* e; (a == "--until" ? untilAt : fromAt) = strtoul(argv[++i], &e, 0); if(*e != '=') return usage(); (a == "--until" ? untilIs : fromIs) = strtoul(e + 1, 0, 0); }
    else if(a == "--reset") resetAt = strtoul(argv[++i], 0, 0);
    else if(a == "--from-frame") fromFrame = strtoul(argv[++i], 0, 0);
    else if(a == "--set") { std::string v = argv[++i]; auto e = v.find('='); if(e == std::string::npos) return usage(); sets.push_back({v.substr(0, e).c_str(), v.substr(e + 1).c_str()}); }
    else if(a == "--press") { std::string v = argv[++i]; auto e = v.find('@'); u32 x, y; if(e == std::string::npos || sscanf(v.c_str() + e + 1, "%u-%u", &x, &y) != 2) return usage(); headless.presses.push_back({v.substr(0, e).c_str(), x, y}); }
    else if(a == "--shot") { std::string v = argv[++i]; auto e = v.rfind('@'); if(e == std::string::npos) return usage(); shots.push_back({v.substr(0, e), (u32)strtoul(v.c_str() + e + 1, 0, 0)}); }
    else if(a == "--mem") { char* e; Memory m; m.at = strtoul(argv[++i], &e, 0); if(*e != ',') return usage(); m.size = strtoul(e + 1, &e, 0); if(*e != ',') return usage(); m.file = e + 1; memories.push_back(m); }
    else if(a == "--fb") fb = argv[++i];
    else if(a == "--checks") m32x.checks.enabled = true;
    else if(a == "--noise") m32x.checks.seed = atoi(argv[++i]);
    else if(a == "--video") { headless.movie = fopen(argv[++i], "wb"); if(!headless.movie) { fprintf(stderr, "can't write %s\n", argv[i]); return 1; } }
    else if(a == "--counters") json = argv[++i];
    else return usage();
  }

  ares::platform = &headless;
  mia::construct();
  headless.game = mia::Medium::create("Mega 32X");
  if(headless.game->load(argv[1]) != successful) { fprintf(stderr, "can't load %s\n", argv[1]); return 1; }
  headless.machine = mia::System::create("Mega 32X");
  if(headless.machine->load() != successful) return 1;
  ares::MegaDrive::option("Recompiler", fast ? "true" : "false");
  ares::MegaDrive::option("32X/enabled", timed ? "1" : "0");
  ares::MegaDrive::option("32X/profile", profile ? "1" : "0");
  for(auto& s : sets) if(!m32x.timing.option(s.first, s.second)) { fprintf(stderr, "no parameter %s\n", (const char*)s.first); return 2; }
  if(!ares::MegaDrive::load(headless.root, "[Sega] Mega 32X (NTSC-U)")) return 1;
  auto plug = [&](const char* name, const char* what) { if(auto port = headless.root->find<ares::Node::Port>(name)) { port->allocate(what); port->connect(); } };
  plug("Cartridge Slot", "");
  plug("Controller Port 1", "Fighting Pad");
  headless.root->power();

  FILE* fbFile = fb ? fopen(fb, "wb") : nullptr;
  auto began = std::chrono::steady_clock::now();
  bool shown = m32x.vdp.framebufferActive, counting = !fromAt && !fromFrame, done = false;
  auto value = [](u32 at) { return (u32)readMemory(at) << 16 | readMemory(at + 2); };
  u32 pictures = 0, countFrom = 0;
  for(headless.frame = 0; headless.frame < frames && !done; headless.frame++) {
    //the Reset button as on the console: the 68000 starts anew, the 32X stays on with its registers, and its SH-2s only get the interrupt VRES
    if(headless.frame == resetAt) {
      ares::MegaDrive::cpu.power(true); ares::MegaDrive::apu.power(true); ares::MegaDrive::scheduler.power(ares::MegaDrive::cpu);
      m32x.shm.irq.vres.active = m32x.shs.irq.vres.active = 1;
    }
    m32x.checks.frame = headless.frame;
    headless.root->run();
    if(!counting && (fromAt ? value(fromAt) == fromIs : headless.frame >= fromFrame)) { counting = true; m32x.timing.resetCounters(); m32x.shm.timed.instructions = m32x.shs.timed.instructions = 0; countFrom = headless.frame; }
    if(m32x.vdp.framebufferActive != shown) { shown = m32x.vdp.framebufferActive; pictures++; if(fbFile) frameBuffer(fbFile); }
    for(auto& s : shots) if(s.frame == headless.frame) { std::this_thread::sleep_for(std::chrono::milliseconds(50)); shot(s.file.c_str()); }
    if(untilAt && value(untilAt) == untilIs) done = true;
  }
  f64 seconds = std::chrono::duration<f64>(std::chrono::steady_clock::now() - began).count();
  if(m32x.checks.enabled) {
    static const char* who[] = {"main SH-2", "second SH-2", "68000"};
    printf("checks: %zu places\n", m32x.checks.reports.size());
    for(auto& [key, r] : m32x.checks.reports) printf("  %s %s: PC %08x, address %08x, now %x, first in frame %u, %llu times\n", who[r.cpu], (const char*)r.what, r.pc, r.address, r.value, r.frame, (unsigned long long)r.count);
    for(u32 n : range(2)) printf("  %s: lowest stack pointer %08x\n", who[n], m32x.checks.lowest[n]);
  }
  if(fbFile) fclose(fbFile);
  if(headless.movie) { std::this_thread::sleep_for(std::chrono::milliseconds(100)); std::lock_guard<std::mutex> guard(headless.lock); fclose(headless.movie); headless.movie = nullptr; }
  for(auto& m : memories) if(FILE* f = fopen(m.file.c_str(), "wb")) { for(u32 n = 0; n < m.size; n += 2) { u16 v = readMemory(m.at + n); fputc(v >> 8, f); fputc(v, f); } fclose(f); }
  if(json) counters(json, headless.frame - countFrom);
  printf("%u frames, %u pictures, %.1f s (%.2f of real speed)%s\n", headless.frame, pictures, seconds, headless.frame / 59.92 / seconds, untilAt ? (done ? ", reached the end" : ", NOT reached the end") : "");
  headless.root->unload();
  fflush(stdout); if(slog_) fclose(slog_); if(fmpcm) fclose(fmpcm); if(pwmpcm) fclose(pwmpcm); if(pwmraw) fclose(pwmraw); if(commlog) fclose(commlog); if(psgpcm) fclose(psgpcm);
  _Exit(untilAt && !done ? 3 : 0);
}

#include <nall/main.hpp>
auto nall::main(Arguments arguments) -> void {
  std::vector<char*> list{(char*)"ares-headless"};
  for(auto& argument : arguments) list.push_back(argument.get<char>());
  _Exit(run(list.size(), list.data()));
}
