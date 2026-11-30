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
 *   ui_in[2:1] : gain  0 = x4 (default), 1 = x16 (quiet room),
 *                      2 = x2, 3 = x1 (loud music)
 *
 * Audio path: 2nd-order sinc (triangle) decimator over 50 PDM bits per
 * scanline (31.5 kHz, 12 bit), slow up/down DC tracker, gain shift,
 * saturate to 8 bit.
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
  //   divider and pix_x[9:4] is the PDM bit's position n = 0..49 in the row.
  // =====================================================================
  wire pdm_clk = pix_x[3];                   // straight from a flop: glitch free
  assign uio_out = {7'd0, pdm_clk};          // uio[2] (SEL) driven low
  assign uio_oe  = 8'b0000_0101;
  wire _unused = &{ena, ui_in[7:3], uio_in[7:2], uio_in[0]};

  reg dat_r;                                 // input register (synchroniser)
  always @(posedge clk) dat_r <= uio_in[1];

  // take dat_r one clock before the selected CLK edge
  wire smp = (pix_x[3:0] == {~ui_in[0], 3'b111});

  // ---- 2nd-order sinc (triangle) decimator, one output per row.
  //   Weighting the bits of a row by n (rising) and by 49-n (falling) and
  //   adding the rising sum of the previous row to the falling sum of this
  //   row gives a triangle window over two rows: the same response as a
  //   2nd-order CIC with R = 50, with three accumulators instead of four
  //   registers and four adders. Output 0..2450, mid-scale 1225.
  wire [5:0]  n    = pix_x[9:4];
  wire        bit_ = smp & dat_r;
  wire [10:0] w_up = bit_ ? {5'd0, n} : 11'd0;
  wire [10:0] w_dn = bit_ ? {5'd0, 6'd49 - n} : 11'd0;
  wire        row_start = smp && (n == 6'd0);
  reg  [10:0] up, dn, sv;                    // this row rising / falling, last row rising
  wire [11:0] tri_out = {1'b0, sv} + {1'b0, dn};

  // ---- DC removal (up/down tracker, DC = 1024 + avg, mid-scale 1225), gain
  reg  [8:0]  avg;
  wire [11:0] diff = tri_out - {3'b010, avg};
  wire [15:0] dx   = {{4{diff[11]}}, diff};
  reg  [15:0] gsh;
  always @* begin
    case (ui_in[2:1])
      2'd0:    gsh = dx << 2;
      2'd1:    gsh = dx << 4;
      2'd2:    gsh = dx << 1;
      default: gsh = dx;
    endcase
  end
  wire       fits = (gsh[15:7] == {9{gsh[15]}});
  wire [7:0] gsat = fits ? gsh[7:0] : (gsh[15] ? 8'h81 : 8'h7F);

  reg  [7:0] arow;                           // audio sample for this row

  always @(posedge clk) begin
    if (~rst_n) begin
      up <= 0; dn <= 0; sv <= 0;             // keeps gate-level sim free of X
      arow <= 0;
    end else if (row_start) begin
      arow <= gsat;                          // previous two rows complete
      sv   <= up;
      up   <= w_up;
      dn   <= w_dn;
    end else begin
      up <= up + w_up;
      dn <= dn + w_dn;
    end
  end

  // =====================================================================
  // Scene (album-cover style: black field, outlined prism, six bands)
  //   prism  : apex (320,80), base y = 288, faces slope 9/16 (half base 117)
  //   beam   : rises along 4y + x = 1004 into the left face at (260,186)
  //   inside : faint white wedge spreading from the entry point
  //   rainbow: virtual apex (300,186) behind the right face; at row h = y-186
  //            it starts at x = 300 + h*(352 + arow)/128, i.e. 300 + 2.75h
  //            plus the audio shift arow*h/128, and has 6 bands of h/2,
  //            clipped to outside the glass, so it leaves the face as a strip.
  //   brightness of all light follows the audio loudness (peak envelope),
  //   rendered as an ordered on/off dot pattern.
  // =====================================================================
  localparam [9:0] Y0 = 10'd186;

  // the fan for row index h is set up in the hblank of row Y0+h and drawn on
  // the next row, so h = y - Y0 in hblank and y - Y0 - 1 while drawing
  wire       hbl   = (pix_x >= 10'd640);
  wire [9:0] hfull = pix_y - {Y0[9:1], ~hbl};    // Y0 is even
  wire [6:0] h     = hfull[6:0];
  wire row_ok = (hfull[9:7] == 3'd0) && (h != 7'd0);

  // ---- per-row: start = 300 + h*M/128 with M = 352 + arow (serial, LSB first)
  //      one register serves as multiply accumulator and then as fan start
  reg  [9:0] start;
  reg  [6:0] r;        // band phase: 2*(x-start) mod h
  reg  [2:0] k;        // current band, 6 = past the red edge

  wire [8:0] mul_m = 9'd352 + {arow[7], arow};    // 225..479
  wire [2:0] bidx  = pix_x[2:0] - 3'd1;           // 641..647 -> h bit 0..6
  wire       last  = (pix_x == 10'd648);
  wire [9:0] addend = last ? 10'd300 : (h[bidx] ? {1'b0, mul_m} : 10'd0);
  wire [9:0] sum   = start + addend;
  wire [7:0] r2    = {1'b0, r} + 8'd2;
  wire       fan_run = row_ok && !hbl && (pix_x >= start) && (k < 3'd6);

  // ---- loudness envelope -> brightness
  reg  [5:0] env;
  wire [6:0] amag = arow[7] ? ~arow[6:0] : arow[6:0];  // |arow|
  wire [5:0] mag  = amag[6] ? 6'h3F : amag[5:0];        // full brightness from 64

  always @(posedge clk) begin
    if (~rst_n) begin
      avg <= 9'd201; start <= 0; r <= 0; k <= 3'd6;
      env <= 0;
    end else begin
      if (pix_x == 10'd640) begin
        start <= 0;
        r <= 0;
        k <= 0;
        // DC tracker, ~7.9 kHz steps of 1 LSB
        if (pix_y[1:0] == 2'd0) avg <= arow[7] ? avg - 9'd1 : avg + 9'd1;
        // peak envelope: instant attack, ~130 ms decay
        if (mag > env) env <= mag;
        else if (pix_y[5:0] == 6'd0 && env != 6'd0) env <= env - 6'd1;
      end else if (pix_x > 10'd640 && pix_x < 10'd648) begin
        start <= {1'b0, sum[9:1]};               // (acc + bit*M) >> 1
      end else if (last) begin
        start <= sum;                            // + 300
      end else if (fan_run) begin
        if (r2 >= {1'b0, h}) begin
          r <= r2[6:0] - h;
          k <= k + 3'd1;
        end else begin
          r <= r2[6:0];
        end
      end
    end
  end

  // ---- prism: inside when |x-320| <= w = 9/16*(y-80), 80 <= y <= 288
  wire [9:0]  sx   = pix_x - 10'd320;
  wire [9:0]  ax   = sx[9] ? ~sx : sx;              // |x-320| (left side 1 px wider)
  wire [9:0]  t    = pix_y - 10'd80;
  wire [9:0]  w    = {1'b0, t[9:1]} + {4'b0000, t[9:4]};
  wire [9:0]  gap  = w - ax;
  wire in_y     = (pix_y >= 10'd80) && (pix_y <= 10'd288);
  wire in_glass = in_y && !gap[9];
  wire edge_px  = in_glass && ((gap[8:2] == 7'd0) || (pix_y >= 10'd287));
  wire _unused_p = &{t[0], gap[1:0]};

  // ---- incoming beam (4y + x = 1004) and the wedge inside the glass
  wire [11:0] bl  = {pix_y, 2'b00} + {2'b00, pix_x} - 12'd998;
  wire in_beam    = !in_glass && (pix_x < 10'd320) && (bl < 12'd13);
  wire [9:0] u    = pix_x - 10'd260;           // distance from the entry point
  wire [9:0] v    = pix_y - Y0;
  wire in_wedge   = in_glass && !u[9] && !v[9] &&
                    ({v, 3'b000} >= {3'b000, u}) && ({1'b0, v, 2'b00} <= {3'b000, u});
  wire fan_px     = fan_run && !in_glass;

  // ---- light colour, shown on a loudness-dependent share of an ordered
  //      4x4 dot pattern (silence still glows at 4/16)
  reg  [5:0] ray;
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

  wire [3:0] bayer = {pix_x[0] ^ pix_y[0], pix_y[0], pix_x[1] ^ pix_y[1], pix_y[1]};
  wire       lit   = (bayer[3:2] == 2'd0) || (bayer <= env[5:2]);  // 4/16 .. 16/16

  always @* begin
    {R, G, B} = 6'd0;
    if (video_active) begin
      if (lit)     {R, G, B} = ray;
      if (edge_px) {R, G, B} = 6'b101010;
    end
  end

endmodule
