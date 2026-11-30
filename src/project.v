/*
 * Prism: white light enters a glass prism and leaves as a rainbow fan.
 * The rainbow is driven live by a PDM MEMS microphone (e.g. Adafruit 4346).
 *
 * Racing the beam, every screen row is a moment in time (one row = 31.8 us),
 * so each row of the rainbow is shifted sideways by the audio sample taken
 * just before that row is drawn. The fan's colour bands therefore trace the
 * actual waveform down the screen (~10 ms of audio per frame), with the
 * swing growing with distance from the prism. No sample buffer is needed.
 *
 * Microphone wiring (uio PMOD, top row):
 *   uio[0]  out  PDM CLK  (25.175 MHz / 16 = 1.57 MHz)
 *   uio[1]  in   PDM DAT
 *   uio[2]  out  SEL      (driven low: mono / left channel)
 *   GND, 3V3
 *
 * Inputs:
 *   ui_in[0]   : DAT sample point. 0 = end of CLK-high (default, SEL=GND mics)
 *                                 1 = end of CLK-low
 *   ui_in[2:1] : gain  0 = normal (default), 1 = x2 (quiet room),
 *                      2 = x1/4, 3 = x1/16 (loud music)
 *
 * Audio path: 3rd-order CIC decimator, R = 50 (one output per scanline,
 * 31.5 kHz, 17 bit), slow up/down DC tracker, gain shift, saturate to 8 bit.
 */

`default_nettype none

module tt_um_johnzzhang_prism(
  input  wire [7:0] ui_in,
  output wire [7:0] uo_out,
  input  wire [7:0] uio_in,
  output wire [7:0] uio_out,
  output wire [7:0] uio_oe,
  input  wire       ena,
  input  wire       clk,
  input  wire       rst_n
);

  wire hsync, vsync, video_active;
  wire [9:0] pix_x, pix_y;
  reg  [1:0] R, G, B;

  assign uo_out = {hsync, B[0], G[0], R[0], vsync, B[1], G[1], R[1]};

  hvsync_generator hvsync_gen(
    .clk(clk), .reset(~rst_n),
    .hsync(hsync), .vsync(vsync), .display_on(video_active),
    .hpos(pix_x), .vpos(pix_y)
  );

  // =====================================================================
  // PDM microphone front end
  //   One line is 800 clocks = 50 PDM clocks, so pix_x[3:0] is the clock
  //   divider and the CIC dumps exactly once per row, just before hblank.
  // =====================================================================
  wire pdm_clk = pix_x[3];                   // straight from a flop: glitch free
  assign uio_out = {7'd0, pdm_clk};          // uio[2] (SEL) driven low
  assign uio_oe  = 8'b0000_0101;
  wire _unused = &{ena, ui_in[7:3], uio_in[7:2], uio_in[0]};

  reg dat_r;                                 // input register (synchroniser)
  always @(posedge clk) dat_r <= uio_in[1];

  // take dat_r one clock before the selected CLK edge
  wire smp  = (pix_x[3:0] == {~ui_in[0], 3'b111});
  wire dump = smp && (pix_x[9:4] == 6'd39);  // x = 639 (or 631)

  // ---- CIC3, R = 50: output 0..125000, 17 bit modular arithmetic
  reg  [16:0] i1, i2, i3;                    // integrators (PDM rate)
  reg  [16:0] c1, c2, c3;                    // comb delays (row rate)
  wire [16:0] d1 = i3 - c1;
  wire [16:0] d2 = d1 - c2;
  wire [16:0] d3 = d2 - c3;                  // decimated sample (when dump)

  // ---- DC removal (up/down tracker around mid-scale 62500), gain, saturate
  reg  [12:0] avg;                           // DC estimate = 57344 + avg
  wire [16:0] diff = d3 - {4'b0111, avg};
  reg  [16:0] gsh;
  always @* begin
    case (ui_in[2:1])
      2'd0:    gsh = {diff[16], diff[16:1]};
      2'd1:    gsh = diff;
      2'd2:    gsh = {{3{diff[16]}}, diff[16:3]};
      default: gsh = {{5{diff[16]}}, diff[16:5]};
    endcase
  end
  wire       fits = (gsh[16:7] == {10{gsh[16]}});
  wire [7:0] gsat = fits ? gsh[7:0] : (gsh[16] ? 8'h81 : 8'h7F);

  reg  [7:0] arow;                           // audio sample for this row

  always @(posedge clk) begin
    if (~rst_n) begin
      i1 <= 0; i2 <= 0; i3 <= 0;
      c1 <= 0; c2 <= 0; c3 <= 0;           // keeps gate-level sim free of X
      arow <= 0;
    end else begin
      if (smp) begin
        i1 <= i1 + {16'd0, dat_r};
        i2 <= i2 + i1;
        i3 <= i3 + i2;
      end
      if (dump) begin
        c1   <= i3;
        c2   <= d1;
        c3   <= d2;
        arow <= gsat;
      end
    end
  end

  // =====================================================================
  // Scene
  //   prism : apex (260,70), base y = 230, faces slope 5/8 (half base 100)
  //   white beam rises into the left face at (210,150), crosses parallel to
  //   the base (minimum deviation) and leaves the right face at (310,150).
  //   rainbow: from (310,150); at row h = y-150 it spans
  //            x = 310 + 3h/4 + D ... 310 + 11h/4 + D   in 8 bands of h/4
  //            D = arow * h / 512 (audio swing grows away from the prism)
  // =====================================================================
  localparam [9:0] Y0 = 10'd150;

  wire [9:0] ny   = pix_y + 10'd1;
  wire       hbl  = (pix_x >= 10'd640);
  wire [9:0] hfull = (hbl ? ny : pix_y) - Y0;  // row index below exit point
  wire [8:0] h    = hfull[8:0];
  wire _unused_h  = hfull[9];
  wire row_ok = (pix_y > Y0) && (pix_y < 10'd480);

  // ---- per-row: sample audio, D = arow*h/512 (serial, LSB first), fan start
  reg  [7:0] acc;      // signed product accumulator
  reg  [9:0] start;    // fan's left (violet) edge
  reg  [9:0] r;        // band phase: 4*(x-start) mod h
  reg  [3:0] k;        // current band, 8 = past the red edge
  reg  [4:0] frame;

  wire [3:0] bidx  = pix_x[3:0] - 4'd1;      // 641..649 -> h bit 0..8
  wire       hbit  = h[bidx];
  wire [8:0] msum  = {acc[7], acc} + (hbit ? {arow[7], arow} : 9'd0);
  wire [9:0] r4    = r + 10'd4;
  wire       fan_on = row_ok && !hbl && (pix_x >= start) && !k[3];

  always @(posedge clk) begin
    if (~rst_n) begin
      avg <= 13'd5156; acc <= 0; start <= 0; r <= 0; k <= 4'd8;
      frame <= 0;
    end else begin
      if (pix_x == 10'd640) begin
        acc  <= 0;
        // DC tracker, ~7.9 kHz steps of 1 LSB
        if (pix_y[1:0] == 2'd0) avg <= arow[7] ? avg - 13'd1 : avg + 13'd1;
        if (pix_y == 10'd480) frame <= frame + 5'd1;
      end else if (pix_x > 10'd640 && pix_x < 10'd650) begin
        acc <= msum[8:1];                    // (acc + bit*a) >>> 1
      end else if (pix_x == 10'd650) begin
        start <= 10'd310 + {1'b0, h} - {3'b000, h[8:2]} + {{2{acc[7]}}, acc};
        r <= 0;
        k <= 0;
      end else if (fan_on) begin
        if (r4 >= {1'b0, h}) begin
          r <= r4 - {1'b0, h};
          k <= k + 4'd1;
        end else begin
          r <= r4;
        end
      end
    end
  end

  // ---- prism (8*|x-260| <= 5*(y-70), 70 <= y <= 230)
  wire [9:0]  sx   = pix_x - 10'd260;
  wire [9:0]  ax   = sx[9] ? (10'd0 - sx) : sx;
  wire [9:0]  t    = pix_y - 10'd70;
  wire [12:0] lhs  = {ax, 3'b000};
  wire [12:0] rhs  = {1'b0, t, 2'b00} + {3'b000, t};
  wire in_y    = (pix_y >= 10'd70) && (pix_y <= 10'd230);
  wire in_glass  = in_y && (lhs <= rhs);
  wire edge_px = in_glass && ((lhs + 13'd20 > rhs) || (pix_y >= 10'd228));

  // ---- white beam: incoming line 4y + x = 810, then horizontal in_glass
  wire [11:0] bl   = {pix_y, 2'b00} + {2'b00, pix_x};
  wire in_beam  = !in_glass && (pix_x < 10'd260) && (bl >= 12'd800) && (bl <= 12'd820);
  wire mid_beam = in_glass && (pix_y >= Y0 - 10'd2) && (pix_y <= Y0 + 10'd2);
  wire [5:0] ph = pix_x[5:0] - {frame, 1'b0};  // travelling brightness pulses
  wire hot = ph[5];
  wire _unused_ph = &{ph[4:0], msum[0]};

  always @* begin
    {R, G, B} = 6'd0;
    if (video_active) begin
      if (in_glass)   {R, G, B} = {2'd0, 2'd1, 2'd1};
      if (edge_px)  {R, G, B} = {2'd1, 2'd3, 2'd3};
      if (mid_beam) {R, G, B} = 6'b111111;
      if (in_beam)  {R, G, B} = hot ? 6'b111111 : 6'b101010;
      if (fan_on) begin
        case (k[2:0])
          3'd0: {R, G, B} = {2'd2, 2'd0, 2'd3};  // violet
          3'd1: {R, G, B} = {2'd0, 2'd0, 2'd3};  // blue
          3'd2: {R, G, B} = {2'd0, 2'd2, 2'd3};  // sky
          3'd3: {R, G, B} = {2'd0, 2'd3, 2'd0};  // green
          3'd4: {R, G, B} = {2'd2, 2'd3, 2'd0};  // lime
          3'd5: {R, G, B} = {2'd3, 2'd3, 2'd0};  // yellow
          3'd6: {R, G, B} = {2'd3, 2'd1, 2'd0};  // orange
          default: {R, G, B} = {2'd3, 2'd0, 2'd0}; // red
        endcase
      end
    end
  end

endmodule
