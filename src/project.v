/*
 * Prism: white light enters a glass prism and leaves as a rainbow fan.
 * The rainbow is driven live by a PDM MEMS microphone (e.g. Adafruit 4346).
 *
 * Racing the beam, every screen row is a moment in time (one row = 31.8 us),
 * so each row of the rainbow is shifted sideways by the audio sample taken
 * just before that row is drawn. The slanted colour bands therefore ripple
 * with the actual waveform, the swing growing with distance from the prism.
 * The brightness of all the light follows the loudness. No sample buffer.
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
  // Scene (album-cover style: black field, outlined prism, six bands)
  //   prism  : apex (320,130), base y = 338, faces slope 9/16 (half base 117)
  //   beam   : rises along 4y + x = 1204 into the left face at (260,236)
  //   inside : faint white wedge spreading from the entry point
  //   rainbow: virtual apex (300,236) behind the right face; at row h = y-236
  //            x = 300 + 11h/4 + D ... 300 + 13h/2 + D, 6 bands of 5h/8,
  //            clipped to outside the glass, so it leaves the face as a strip.
  //            D = arow * h / 128: the per-row audio shift, growing with
  //            distance, ripples the slanted bands up and down.
  //   brightness of all light follows the audio loudness (peak envelope,
  //   updated once per frame), rendered with 4x4 ordered dither.
  // =====================================================================
  localparam [9:0] Y0 = 10'd236;

  wire [9:0] ny    = pix_y + 10'd1;
  wire       hbl   = (pix_x >= 10'd640);
  wire [9:0] hfull = (hbl ? ny : pix_y) - Y0;  // row index below the apex
  wire [6:0] h     = hfull[6:0];
  wire _unused_h   = &{hfull[9:7]};
  wire row_ok = (pix_y > Y0) && (pix_y < Y0 + 10'd128);

  // ---- per-row: D = arow*h/128 (serial, LSB first), fan start
  reg  [7:0] acc;      // signed product accumulator
  reg  [9:0] start;    // fan's left (violet) edge
  reg  [9:0] r;        // band phase: 8*(x-start) mod 5h
  reg  [2:0] k;        // current band, 6 = past the red edge

  wire [2:0] bidx  = pix_x[2:0] - 3'd1;      // 641..647 -> h bit 0..6
  wire       hbit  = h[bidx];
  wire [8:0] msum  = {acc[7], acc} + (hbit ? {arow[7], arow} : 9'd0);
  wire [9:0] h5    = {1'b0, h, 2'b00} + {3'b000, h};
  wire [9:0] r8    = r + 10'd8;
  wire       fan_run = row_ok && !hbl && (pix_x >= start) && (k < 3'd6);

  // ---- loudness envelope -> brightness level (once per frame)
  reg  [6:0] env;
  reg  [3:0] lvl;
  wire [6:0] mag = arow[7] ? ~arow[6:0] : arow[6:0];

  always @(posedge clk) begin
    if (~rst_n) begin
      avg <= 13'd5156; acc <= 0; start <= 0; r <= 0; k <= 3'd6;
      env <= 0; lvl <= 0;
    end else begin
      if (pix_x == 10'd640) begin
        acc <= 0;
        // DC tracker, ~7.9 kHz steps of 1 LSB
        if (pix_y[1:0] == 2'd0) avg <= arow[7] ? avg - 13'd1 : avg + 13'd1;
        // peak envelope: instant attack, ~130 ms decay
        if (mag > env) env <= mag;
        else if (pix_y[4:0] == 5'd0 && env != 7'd0) env <= env - 7'd1;
        if (pix_y == 10'd480) lvl <= env[6:3];
      end else if (pix_x > 10'd640 && pix_x < 10'd648) begin
        acc <= msum[8:1];                    // (acc + bit*a) >>> 1
      end else if (pix_x == 10'd650) begin
        // 300 + 2h + h/2 + h/4 + D
        start <= 10'd300 + {2'b00, h, 1'b0} + {4'b0000, h[6:1]} + {5'b00000, h[6:2]}
                 + {{2{acc[7]}}, acc};
        r <= 0;
        k <= 0;
      end else if (fan_run) begin
        if (r8 >= h5) begin
          r <= r8 - h5;
          k <= k + 3'd1;
        end else begin
          r <= r8;
        end
      end
    end
  end

  // ---- prism (16*|x-320| <= 9*(y-130), 130 <= y <= 338)
  wire [9:0]  sx   = pix_x - 10'd320;
  wire [9:0]  ax   = sx[9] ? (10'd0 - sx) : sx;
  wire [9:0]  t    = pix_y - 10'd130;
  wire [13:0] lhs  = {ax, 4'b0000};
  wire [13:0] rhs  = {1'b0, t, 3'b000} + {4'b0000, t};
  wire in_y     = (pix_y >= 10'd130) && (pix_y <= 10'd338);
  wire in_glass = in_y && (lhs <= rhs);
  wire edge_px  = in_glass && ((lhs + 14'd36 > rhs) || (pix_y >= 10'd337));

  // ---- incoming beam (4y + x = 1204) and the wedge inside the glass
  wire [11:0] bl  = {pix_y, 2'b00} + {2'b00, pix_x};
  wire in_beam    = !in_glass && (pix_x < 10'd320) && (bl >= 12'd1198) && (bl <= 12'd1210);
  wire [9:0] u    = pix_x - 10'd260;           // distance from the entry point
  wire [9:0] v    = pix_y - Y0;
  wire [12:0] v8  = {v, 3'b000};
  wire [11:0] v4  = {v, 2'b00};
  wire in_wedge   = in_glass && !u[9] && !v[9] &&
                    (v8 >= {3'b000, u}) && (v4 <= {2'b00, u});
  wire fan_px     = fan_run && !in_glass;

  // ---- light colour, then loudness-scaled with ordered dither
  reg  [5:0] ray;      // {R, G, B} of the light at this pixel, full brightness
  always @* begin
    ray = 6'd0;
    if (in_wedge) ray = 6'b101010;
    if (in_beam)  ray = 6'b111111;
    if (fan_px) begin
      case (k)
        3'd0:    ray = {2'd2, 2'd0, 2'd3};  // violet
        3'd1:    ray = {2'd0, 2'd1, 2'd3};  // blue
        3'd2:    ray = {2'd0, 2'd3, 2'd0};  // green
        3'd3:    ray = {2'd3, 2'd3, 2'd0};  // yellow
        3'd4:    ray = {2'd3, 2'd1, 2'd0};  // orange
        default: ray = {2'd3, 2'd0, 2'd0};  // red
      endcase
    end
  end

  wire [4:0] lsum  = {1'b0, lvl} + 5'd4;               // silence still glows faintly
  wire [4:0] level = lsum[4] ? 5'd16 : lsum;           // 4..16 sixteenths
  wire [3:0] bayer = {pix_x[0] ^ pix_y[0], pix_y[0], pix_x[1] ^ pix_y[1], pix_y[1]};

  // c * level/16, dithered: (c*level + bayer) >> 4, never above 3
  wire [5:0] l1 = {1'b0, level};
  wire [5:0] l2 = {level, 1'b0};
  wire [5:0] th = {2'b00, bayer};
  wire [5:0] pr = (ray[5] ? l2 : 6'd0) + (ray[4] ? l1 : 6'd0) + th;
  wire [5:0] pg = (ray[3] ? l2 : 6'd0) + (ray[2] ? l1 : 6'd0) + th;
  wire [5:0] pb = (ray[1] ? l2 : 6'd0) + (ray[0] ? l1 : 6'd0) + th;

  wire _unused_m = &{msum[0], pr[3:0], pg[3:0], pb[3:0]};

  always @* begin
    {R, G, B} = 6'd0;
    if (video_active) begin
      {R, G, B} = {pr[5:4], pg[5:4], pb[5:4]};
      if (edge_px) {R, G, B} = 6'b101010;
    end
  end

endmodule
