/*
 * gen score, gen play (__GEN__, tinySA Ultra): a list of steps played from memory. Included from main.c, commands in sa_cmd.c.
 *
 * The Si4468 stays in TX with OOK from GPIO1, and the CPU keys it through PB9: on and off within a microsecond. During silence
 * the next step is set up, so it is right from its first microsecond. From tone to tone the frequency moves without a gap by the
 * offset register, over 1.8 MHz: the MAX2871 is put in the middle of the tones to come. Over more it moves, with the carrier off.
 * What is changed while the chip sends is on the air some 70 us after the last command, so the commands go out that much ahead.
 * A data step is one packet from the FIFO, 2GFSK as set by "gen data": 4 x AA, 93 0B 51 DE, number of the step, number of the
 * pass (16 bits each, high byte first), then PN9 (x^9 + x^5 + 1, from all ones) to the end of the step, at most 8191 bytes.
 *
 * The times follow the TCXO: the CPU runs on its RC oscillator, a percent off perhaps, and is measured before every play.
 * Step k starts when the steps before it should be over, late steps do not add up. "gen" tells how many were late, which are
 * those without enough time before them: 0.4 ms of silence if the MAX2871 has to move, 0.8 ms for data and after it; 0.2 ms, silent
 * or not, for another strength or a frequency nearby. A step of the same tone or of silence can be 10 us long; in a row they need
 * 14 us each, and under 25 us one may be a few us late now and then, when something else in the firmware has to run.
 */
#define GEN_REACH   935000                      // Hz the Si4468 goes by itself, its offset register ends at 937.5 kHz
#define GEN_SPAN    1800000                     // so far apart, tones share one place of the MAX2871, which is 30 kHz off at most
#define GEN_IF      1070100000ULL               // middle of the flat part of the IF filter, measured on a ZS407
#define GEN_HOP     200                         // us the MAX2871 gets to settle, it needs 140
#define GEN_LEAD    133                         // us from START_TX to the carrier. To the first bit it is 1.16 bits more, the filter's delay
#define GEN_LATE    2                           // us, more is late
#define GEN_QUIET   20                          // us without interrupts before a step
#define GEN_QUIET_MOST 100                      // us, then they get a chance, however short the steps are

// us from the first command until it is on the air, by what is changed: 1 the switch, 2 the drive, 4 the frequency.
// Measured with a QuadRF, in the order of gen_set(). Several at once do not come together: the switch, then the drive, then
// the frequency, 27 us apart (switch and drive), 33 (switch and frequency), 38 (drive and frequency) or 59 (all three).
// gen_lag is the middle of them, gen_last when all are there. In the other order the drive comes 95 us after the frequency
static const uint8_t gen_lag[8]  = { 0, 58, 67, 109, 73, 109, 113, 158 };
static const uint8_t gen_last[8] = { 0, 58, 67, 123, 73, 125, 132, 188 };

static uint32_t gen_rate_q16;                   // CPU clocks per us, Q16
static freq_t   gen_lo;                         // the MAX2871 for the middle frequency
static int32_t  gen_lo_at;                      // Hz the MAX2871 stands beside that
static bool     gen_above;                      // the MAX2871 is above the output frequency
static uint32_t gen_settled;                    // when it will be there
static uint32_t gen_changed;                    // of this, what the Si4468 has to do
static int      gen_lead;                       // us from START_TX to the first bit
static bool     gen_packets;                    // the Si4468 is set for packets, not for the keyed carrier
static bool     gen_packet_runs;
static uint8_t  gen_now_drive, gen_now_switch;
static int16_t  gen_now_offset;
static bool     gen_second_on;
static uint32_t gen_began;
static bool     gen_quiet;                      // without interrupts
static uint32_t gen_quiet_at;                   // since then
static int      gen_packet_len, gen_packet_made;
static uint16_t gen_packet_lfsr;
static uint16_t gen_packet_head[2];
static uint32_t gen_packet_start;               // its first bit is on the air

#define GEN_US(us)  ((uint32_t)(((uint64_t)(us) * gen_rate_q16) >> 16))

// CPU clocks per us from the TCXO / 30 on GPIO1, as in pulse_cal.c. In short steps: the CPU's clock wobbles by some
// 100 ppm, over 6 ms at once that is enough to count one cycle too many. The mean over 32 ms
static bool gen_clock(void)
{
  bool ok = false;
  extChannelDisable(&EXTD1, 9);                 // the CTS wake-up interrupt would fire at 1 MHz
  SI4463_clock_on_gpio1(true);
  RCC->APB2ENR |= RCC_APB2ENR_TIM17EN;
  TIM17->CR1 = 0; TIM17->DIER = 0; TIM17->CCER = 0;
  TIM17->PSC = 0; TIM17->ARR = 0xFFFF;
  TIM17->CCMR1 = TIM_CCMR1_CC1S_0;
  TIM17->CCER = TIM_CCER_CC1E;
  TIM17->EGR = TIM_EGR_UG;
  TIM17->SR = 0;
  TIM17->CR1 = TIM_CR1_CEN;
  palSetPadMode(GPIOB, 9, PAL_MODE_ALTERNATE(1));
  const systime_t start = chVTGetSystemTimeX();
  while (!(TIM17->SR & TIM_SR_CC1IF) && chVTGetSystemTimeX() - start < MS2ST(20)) ;
  if (TIM17->SR & TIM_SR_CC1IF) {
    uint32_t t = pc_capture_time(&TIM17->CCR1, &TIM17->CNT), n = 0;
    uint32_t rate = (STM32_SYSCLK / 1000000) << 16;
    uint64_t cycles = 0;
    for (int i = 0; i < 130 && rate; i++) {
      my_microsecond_delay(i == 0 ? 10 : i == 1 ? 60 : 250);
      const uint32_t now = pc_capture_time(&TIM17->CCR1, &TIM17->CNT);
      n += (((uint64_t)(now - t) << 16) + rate / 2) / rate;
      cycles += now - t;
      t = now;
      rate = n ? (cycles << 16) / n : 0;
    }
    gen_rate_q16 = rate;
    ok = rate > (STM32_SYSCLK / 1000000 * 65536 / 100 * 96) && rate < (STM32_SYSCLK / 1000000 * 65536 / 100 * 104);
  }
  TIM17->CR1 = 0; TIM17->CCER = 0;
  palSetPadMode(GPIOB, 9, PAL_MODE_INPUT_PULLUP);          // CTS input
  SI4463_clock_on_gpio1(false);
  extChannelEnable(&EXTD1, 9);
  return ok;
}

static void gen_loud(void)
{
  if (gen_quiet) {
    gen_quiet = false;
    chSysUnlock();
  }
}

static bool gen_stop(void)
{
  if (gen_expired || (operation_requested & (OP_TOUCH | OP_LEVER)))
    return true;
  if (operation_requested & OP_CONSOLE) {
    if (shell_function || gen_hold)
      return true;
    gen_loud();
    chSysLock();                                // the plug was pulled: goes on from the battery
    if (!shell_function)
      operation_requested &= ~OP_CONSOLE;
    chSysUnlock();
  }
  return false;
}

static uint8_t gen_packet_byte(void)
{
  static const uint8_t head[8] = { 0xAA, 0xAA, 0xAA, 0xAA, 0x93, 0x0B, 0x51, 0xDE };
  const int i = gen_packet_made++;
  if (i < 8)
    return head[i];
  if (i < 12)
    return gen_packet_head[(i - 8) >> 1] >> (i & 1 ? 0 : 8);
  uint8_t b = 0;
  for (int j = 0; j < 8; j++) {
    const uint16_t bit = ((gen_packet_lfsr >> 8) ^ (gen_packet_lfsr >> 4)) & 1;
    gen_packet_lfsr = ((gen_packet_lfsr << 1) | bit) & 0x1FF;
    b = (b << 1) | bit;
  }
  return b;
}

static void gen_packet_fill(int n)
{
  uint8_t b[16];
  while (n > 0 && gen_packet_made < gen_packet_len) {
    int i = 0;
    while (i < 16 && i < n && gen_packet_made < gen_packet_len)
      b[i++] = gen_packet_byte();
    SI4463_packet_fill(b, i);
    n -= i;
  }
}

// The chip has 64 bytes at most, more follow while it sends
static void gen_packet_refill(void)
{
  const int32_t d = GEN_NOW() - gen_packet_start;
  if (d < 0)
    return;
  const int gone = ((uint64_t)d << 16) / gen_rate_q16 * gen_rate / 8000000;
  if (gen_packet_made - gone <= 40)
    gen_packet_fill(16);
}

static void gen_packet_end(void)                // the last bits of a packet may still go out
{
  for (int i = 0; gen_packets && i < 10 && SI4463_sends(); i++) ;
}


// How long after its time it began
static uint32_t gen_late(uint32_t due)
{
  const int32_t d = gen_began - due;
  if (d <= (int32_t)GEN_US(GEN_LATE))           // mostly: a division takes as long as the shortest steps have
    return 0;
  const uint32_t us = ((uint64_t)d << 16) / gen_rate_q16;
  gen_played.late++;
  if (us > gen_played.most)
    gen_played.most = us;
  return us;
}

static bool gen_broke(void)                     // the Si4468 does not answer: whatever it was told last is not certain
{
  if (SI4463_unanswered)
    gen_played.broke = true;
  return gen_played.broke;
}

static bool gen_far(int32_t what)               // the MAX2871 has to move
{
  const int32_t off = GEN_SHIFT(what) - gen_lo_at;
  return test_path != PATH_DIRECT && (off > GEN_REACH || off < -GEN_REACH);
}

// Where the MAX2871 has to stand for step k and the tones that follow without silence: where it is, or in their middle
static int32_t gen_place(int k)
{
  int32_t low = GEN_SHIFT(gen_score[k].what), high = low;
  for (int i = k + 1; i < gen_steps && i < k + 100 && GEN_DRIVE(gen_score[i].what); i++) {
    const int32_t f = GEN_SHIFT(gen_score[i].what), l = f < low ? f : low, h = f > high ? f : high;
    if (h - l > GEN_SPAN)
      break;
    low = l;
    high = h;
  }
  return low >= gen_lo_at - GEN_REACH && high <= gen_lo_at + GEN_REACH ? gen_lo_at : (low + high) / 2;
}

static void gen_settles(uint32_t at)
{
  if ((int32_t)(at - gen_settled) > 0)
    gen_settled = at;
}

static int16_t gen_offset(int32_t what)         // in steps of 28.6 Hz: * 2^21 / 60 MHz
{
  const int32_t off = GEN_SHIFT(what) - gen_lo_at;
  return ((int64_t)(gen_above ? -off : off) * 150119988 + (1LL << 31)) >> 32;
}

static int gen_changes(int32_t what)            // for gen_lag[]
{
  return (gen_now_switch != GEN_SWITCH(what) ? 1 : 0) | (gen_now_drive != GEN_DRIVE(what) ? 2 : 0) | (gen_now_offset != gen_offset(what) ? 4 : 0);
}

// To be called at the time t. Returns when it is on the air
static uint32_t gen_set(int32_t what, uint32_t t)
{
  const int c = gen_changes(what);
  if (!c)
    return t;
  SI4463_wait_CTS();
  if (GEN_NOW() - t > GEN_US(8))                // it still had something to do, the delays count from here
    t = GEN_NOW();
  if ((c & 2) && !SI4463_unanswered)            // else every command waits for a hung chip, with the carrier on
    SI4463_set_output_level(gen_now_drive = GEN_DRIVE(what));
  if ((c & 4) && !SI4463_unanswered)
    si_set_offset(gen_now_offset = gen_offset(what));
  if ((c & 1) && !SI4463_unanswered)
    enable_rx_output(!(gen_now_switch = GEN_SWITCH(what)));
  gen_changed = t + GEN_US(gen_last[c] + ((int32_t)(gen_changed - t) > 0 ? 100 : 5));    // still at the last ones: it may take 95 us more
  gen_settles(gen_changed);                     // a tone after silence shall be right from its beginning
  return t + GEN_US(gen_lag[c]);
}

// Busy until the time is there, then the pin. The last 20 us without interrupts, and they stay off: what has to be on time
// follows at once, and two steps close together have none between them. USB alone has one of 7 us every ms, and now and then
// there is a longer one. False: stopped
static bool gen_wait(uint32_t at, int pin)
{
  int32_t left = at - GEN_NOW();
  if (left > (int32_t)GEN_US(GEN_QUIET) || GEN_NOW() - gen_quiet_at > GEN_US(GEN_QUIET_MOST))
    gen_loud();
  if (gen_stop())
    return false;
  while ((left = at - GEN_NOW()) > (int32_t)GEN_US(GEN_QUIET)) {
    if (gen_stop())
      return false;
    if (gen_packet_runs && gen_packet_made < gen_packet_len && left > (int32_t)GEN_US(60))
      gen_packet_refill();
  }
  if (!gen_quiet) {
    chSysLock();
    gen_quiet = true;
    gen_quiet_at = GEN_NOW();
  }
  while ((int32_t)(at - GEN_NOW()) > 0) ;
  palWriteLine(LINE_RX_CTS, pin);
  gen_began = GEN_NOW();
  return true;
}

// Everything step k needs except its beginning. The carrier is off
static void gen_prepare(int k)
{
  const gen_step_t *s = &gen_score[k];
  const int32_t what = s->what;
  const bool packet = what & GEN_DATA;
  const int32_t place = test_path != PATH_DIRECT ? gen_place(k) : gen_lo_at;
  if (!packet && !gen_packets && place == gen_lo_at && !gen_changes(what))
    return;                                     // the same tone again
  gen_loud();                                   // it takes long
  gen_packet_end();
  if (packet) {
    SI4463_packet_mode(gen_dev);
    gen_packets = true;
  }
  if (place != gen_lo_at) {
    gen_lo_at = (int32_t)(int64_t)(ADF4351_set_frequency(0, gen_lo + place) - gen_lo);
    gen_settles(GEN_NOW() + GEN_US(GEN_HOP));
  }
  chSysLock();                                  // the delays are those of commands right after each other
  gen_set(what, GEN_NOW());
  chSysUnlock();
  if (packet) {
    gen_packet_runs = false;
    gen_packet_len = gen_packet_bytes(s->us);
    gen_packet_made = 0;
    gen_packet_lfsr = 0x1FF;
    gen_packet_head[0] = k;
    gen_packet_head[1] = gen_played.pass;
    gen_packet_fill(64);
  } else if (gen_packets) {
    SI4463_keyed_tx();                          // silent, the pin is low
    gen_settles(GEN_NOW() + GEN_US(GEN_LEAD));
    gen_packets = false;
  }
}

// Late it gets shorter, so that the next step is not late too
static void gen_packet_go(uint32_t due)
{
  gen_packet_start = gen_began + GEN_US(gen_lead);
  const int32_t d = gen_packet_start - due;
  if (d > (int32_t)GEN_US(GEN_LATE))
    gen_packet_len -= ((uint64_t)d << 16) / gen_rate_q16 * gen_rate / 8000000 + 1;
  if (gen_packet_len > 0) {
    SI4463_packet_start(gen_packet_len);
    gen_packet_runs = true;
  }
  gen_began = gen_packet_start;
}

static bool gen_second_changes(int32_t what)
{
  return gen_also && gen_second_on != !!(what & GEN_ALSO);
}

static void gen_second_tone(int32_t what)
{
  if (gen_second_changes(what))
    ADF4351_output(gen_second_on = !gen_second_on);
}

static void gen_play(void)
{
  const bool data = gen_data;
  memset(&gen_played, 0, sizeof gen_played);
  gen_played.any = true;
  if (gen_base >= MAX_LOW_OUTPUT_FREQ)
    gen_also = 0;
  if (gen_also)
    ADF4351_output(false);                      // the second tone only where the score says so
  gen_data = false;
  const bool on = gen_on(gen_base, 1, GEN_LOWEST_DRIVE);      // wakes and tunes everything, with some ms at the faintest
  gen_data = data;
  if (!on)
    goto end;
  SI4463_pause_tx();
  if (gen_broke())
    goto end;
  gen_packets = gen_packet_runs = false;
  gen_lead = GEN_LEAD + 1164000 / gen_rate;
  gen_lo_at = 0;
  gen_now_drive = GEN_LOWEST_DRIVE;
  gen_now_switch = 1;
  gen_now_offset = 0;
  gen_second_on = false;
  gen_above = false;
  if (test_path != PATH_DIRECT) {
    gen_above = real_old_freq[ADF4351_LO] > gen_base;
    gen_lo = ADF4351_set_frequency(0, gen_above ? gen_base + GEN_IF : gen_base - GEN_IF);
    const freq_t f = gen_above ? gen_lo - gen_base : gen_base - gen_lo;
    if (f < GEN_IF - 100000 || f > GEN_IF + 100000)           // not made the way this file thinks
      goto end;
    SI4463_set_freq(f);
  }
  if (!gen_clock() || gen_hash() != gen_sum)
    goto end;
  gen_played.clock = gen_rate_q16;
#ifdef __UI_OFF__
  if (!ui_off)
#endif
    drawMessageBox("ON AIR", "Playing, touch to stop", 0);
  extChannelDisable(&EXTD1, 9);                 // else an interrupt with every pulse
  SI4463_key_mode(true);
  SI4463_packet_setup(gen_rate);
  SI4463_keyed_tx();
  my_microsecond_delay(1000);
  {
    uint64_t t = ((uint64_t)GEN_NOW() << 16) + (uint64_t)2000 * gen_rate_q16;
    gen_settled = gen_changed = GEN_NOW();
    bool air = false;
    int k = 0;
    while (true) {
      const gen_step_t *s = &gen_score[k];
      const uint32_t due = t >> 16;
      const bool sends = GEN_DRIVE(s->what), packet = sends && (s->what & GEN_DATA), key = sends && !packet;
      const bool early = sends && !air;         // it is silent, so it can be set up before its time
      const bool hole = sends && air && (packet || gen_packets || gen_far(s->what));      // cannot follow without silence
      uint32_t at = due;
      int lead = 0;                             // us its commands go out ahead
      if (early) {
        gen_prepare(k);
        if (gen_broke())
          break;
        if ((int32_t)(gen_settled - at) > 0)
          at = gen_settled;
        if (packet)
          lead = gen_lead;
      } else if (sends && !hole)
        lead = gen_lag[gen_changes(s->what)];
      if (!gen_wait(at - GEN_US(lead), key && !hole))
        break;
      if (hole) {
        gen_second_tone(s->what);
        gen_prepare(k);
        if (gen_broke())
          break;
        const uint32_t now = GEN_NOW(), ready = packet ? gen_settled - GEN_US(gen_lead) : gen_settled;
        if (!gen_wait((int32_t)(ready - now) > 0 ? ready : now, key))
          break;
      }
      gen_packet_runs = false;
      if (packet)
        gen_packet_go(due);
      else if (lead)
        gen_began = gen_set(s->what, gen_began);
      const uint32_t late = gen_late(due);
      if (lead && gen_second_changes(s->what) && !gen_wait(due, key))      // that one follows at once
        break;
      gen_second_tone(s->what);
      if (gen_broke())
        break;
      if (late > 100000)                        // hopelessly behind: go on from here
        t += (uint64_t)late * gen_rate_q16;
      air = sends;
      t += (uint64_t)s->us * gen_rate_q16;
      if (++k == gen_steps) {
        k = 0;
        gen_played.pass++;
        if (gen_times && gen_played.pass == gen_times) {
          if (gen_wait(t >> 16, 0)) {
            gen_loud();
            gen_packet_end();
          }
          break;
        }
      }
      gen_played.step = k;
    }
  }
  palClearLine(LINE_RX_CTS);
  gen_loud();
  if (gen_also)
    ADF4351_output(false);
  if (!SI4463_unanswered)
    SI4463_pause_tx();                          // the PA is off before the pin becomes CTS again
  if (SI4463_unanswered)
    SI4463_revive();
  else
    SI4463_key_mode(false);
  extChannelEnable(&EXTD1, 9);
end:
  if (gen_expired)
    gen_lost = true;
  gen_off();
  ADF4351_output(true);                         // as ever, the chip itself is asleep
  clear_frequency_cache();                      // the chips are not where the firmware left them
  dirty = true;
  if (operation_requested & (OP_TOUCH | OP_LEVER)) {      // it stopped the play and is not for the menu
    if (operation_requested & OP_TOUCH)
      wait_user();
    chSysLock();
    operation_requested &= ~(OP_TOUCH | OP_LEVER);
    chSysUnlock();
  }
#ifdef __UI_OFF__
  if (!ui_off)
#endif
  {
    redraw_request |= REDRAW_CAL_STATUS | REDRAW_AREA | REDRAW_FREQUENCY;
    draw_menu();
  }
}
