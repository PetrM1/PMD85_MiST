//============================================================================
// 
//  Ondra_SPO186 replica for MiST
//  2022 Petr Mrzena
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//
//============================================================================

`default_nettype none

module PMD85
(
   input         CLOCK_27[0],   // Input clock 27 MHz

   output  [5:0] VGA_R,
   output  [5:0] VGA_G,
   output  [5:0] VGA_B,
   output        VGA_HS,
   output        VGA_VS,

   output        LED,

   output        AUDIO_L,
   output        AUDIO_R,

   input         SPI_SCK,
   output        SPI_DO,
   input         SPI_DI,
   input         SPI_SS2,
   input         SPI_SS3,
   input         CONF_DATA0,

   output [12:0] SDRAM_A,
   inout  [15:0] SDRAM_DQ,
   output        SDRAM_DQML,
   output        SDRAM_DQMH,
   output        SDRAM_nWE,
   output        SDRAM_nCAS,
   output        SDRAM_nRAS,
   output        SDRAM_nCS,
   output  [1:0] SDRAM_BA,
   output        SDRAM_CLK,
   output        SDRAM_CKE,

   input         UART_RX,
   output        UART_TX
);


`include "build_id.v"


localparam CONF_STR =
{
   "PMD85;;",
   "-;",	
   "F1,rmmmrm,Load to ROM Pack;",

   "T9,Eject ROM Pack;",
   "-;",
   "O8,PMD85 version,2A,3;",
   "O12,Video,Green,TV,RGB,ColorACE;",
   "O34,Port K2,None,MIF85 (Sound),Mouse,Musica (Sound - obsolete);",
   "O56,Port K3,None,Joystick,PMD32 (4xFloppy);",
   "O7,Port K4,None,Joystick;",

   "S0,p32,Drive A;",
   "S1,p32,Drive B;",
   "S2,p32,Drive C;",
   "S3,p32,Drive D;",

   "-;",
   "T0,Reset PMD;",
   "V,v",`BUILD_DATE 
};

 

////////////////////   CLOCKS   ///////////////////

wire pll_locked;
wire clk_sys;    // 18,432 MHz clock
wire clk_video2x;// 2*sys_clk = 36,865 MHz
wire clk_SDRAM;  // 4*sys_clk = 73,731 MHz

pll pll
(
   .inclk0(CLOCK_27[0]),
   .locked(pll_locked),
   .c0(clk_sys),
   .c1(clk_SDRAM),
   .c2(clk_video2x)
);



//////////////////   MIST ARM I/O   ///////////////////
wire        key_pressed;  // 1-make (pressed), 0-break (released)
wire        key_extended; // extended code
wire  [7:0] key_code;     // key scan code
wire        key_strobe;   // key data valid

wire  [8:0] mouse_x;
wire  [8:0] mouse_y;
wire  [3:0] mouse_z;
wire  [7:0] mouse_flags;  // YOvfl, XOvfl, dy8, dx8, 1, mbtn, rbtn, lbtn
wire        mouse_strobe; // mouse data is valid on mouse_strobe

wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire  [7:0] ioctl_data;
wire        ioctl_download;
wire  [7:0] ioctl_index;
wire        ioctl_wait;

wire  [3:0] img_mounted;
wire        img_readonly = 1'b0;
wire [63:0] img_size;
wire [31:0] sd_lba;
wire  [3:0] sd_rd;
wire  [3:0] sd_wr;
wire  [3:0] sd_ack;
wire  [8:0] sd_buff_addr;
wire  [7:0] sd_buff_dout;
wire  [7:0] sd_buff_din;
wire        sd_buff_wr;


wire  [31:0] joystick_0;
wire  [31:0] joystick_1;
wire  [1:0] buttons;
wire  [1:0] switches;
wire        scandoubler_disable;
wire        ypbpr;
wire        no_csync;

// status word wires
wire [31:0] status;


user_io #(.STRLEN($size(CONF_STR)>>3), .SD_IMAGES (4)) user_io
(
    .clk_sys(clk_sys),
    .clk_sd(clk_sys),
    .SPI_SS_IO(CONF_DATA0),
    .SPI_CLK(SPI_SCK),
    .SPI_MOSI(SPI_DI),
    .SPI_MISO(SPI_DO),

    .conf_str(CONF_STR),

    .status(status),
    .scandoubler_disable(scandoubler_disable),
    .ypbpr(ypbpr),
    .no_csync(no_csync),
    .buttons(buttons),
    .switches(switches),
    .joystick_0(joystick_0),
    .joystick_1(joystick_1),
    .key_pressed(key_pressed),
    .key_extended(key_extended),
    .key_code(key_code),
    .key_strobe(key_strobe),

     // mouse data
    .mouse_x(mouse_x),
    .mouse_y(mouse_y),
    .mouse_z(mouse_z),
    .mouse_flags(mouse_flags),
    .mouse_strobe(mouse_strobe),
    
    .sd_conf        (1'b0),
    .sd_sdhc        (1'b1),
    .sd_cnt         (8'd1),
    .sd_lba         (sd_lba),
    .sd_rd          (sd_rd),
    .sd_wr          (sd_wr),
    .sd_ack_x       (sd_ack),
    .sd_buff_addr   (sd_buff_addr),
    .sd_dout        (sd_buff_dout),
    .sd_dout_strobe (sd_buff_wr),
    .sd_din         (sd_buff_din),
    .img_mounted    (img_mounted),
    .img_size       (img_size)
);

data_io data_io (
   .clk_sys(clk_sys),
   .SPI_SCK(SPI_SCK), 
   .SPI_SS2(SPI_SS2), 
   .SPI_DI(SPI_DI),
   .ioctl_download(ioctl_download),
   .ioctl_index(ioctl_index),
   .ioctl_wr(ioctl_wr),
   .ioctl_addr(ioctl_addr),
   .ioctl_dout(ioctl_data)
);

////////////////////////   SDRAM   ///////////////////////////////

wire  [7:0] sdram_in;
wire  [7:0] sdram_out;
wire [24:0] sdram_a;
wire        sdram_we;
wire        sdram_rd;
wire        sdram_refresh;
wire        sdram_ready;
wire        sdram_ack;

sdram ram
(
   .*,
   .init(~pll_locked),
   .clk(clk_SDRAM),
   .dout(sdram_out),
   .din (sdram_in),
   .addr(sdram_a),
   .we(sdram_we),
   .rd(sdram_rd),
   .ready(sdram_ready),
   .refresh(sdram_refresh),
   .ack(sdram_ack)
);


//////////////////   PMD85 core   //////////////////
wire  [7:0] joy = joystick_0[7:0] | joystick_1[7:0];

wire LED_GREEN;
wire LED_YELLOW;
wire LED_RED;
wire       clk_video;
wire       SR_n;
wire       SD_n;
wire       ZAT_n;
wire       pixel;
wire       beeper;
wire [7:0] MIF85_left;
wire [7:0] MIF85_right;
wire [2:0] musica_out;
wire [4:0] joystick  = { (joy[7:4] == 4'b0000), ~joy[1], ~joy[0], ~joy[3], ~joy[2] };
wire       RxD = 1'b1;
wire       TxD;
wire [7:0] PMD_R;
wire [7:0] PMD_G;
wire [7:0] PMD_B;

wire key_f12 = (key_code == 8'h07) & ~key_extended;


reg key_tgl, mouse_tgl;
always @(posedge clk_sys) begin
   if (key_strobe & ~key_f12)   key_tgl   <= ~key_tgl;
   if (mouse_strobe) mouse_tgl <= ~mouse_tgl;
end


wire reset = status[0] | buttons[1] | ~pll_locked;

PMD85_core PMD85_core
(
   .clk_sys(clk_sys),
   .reset_main(reset),
   .ps2_key({key_tgl, key_pressed, key_extended, key_code}),
   .ps2_mouse({mouse_tgl, mouse_y[7:0], mouse_x[7:0], mouse_flags}),
   .joystick(joystick),
   
   .clk_video(clk_video),
   .SR_n(SR_n),
   .SD_n(SD_n),
   .ZAT_n(ZAT_n),

   .pixel(pixel),
   .VGA_R(PMD_R),
   .VGA_G(PMD_G),
   .VGA_B(PMD_B),

   .lineIn(1'b0),
   .RxD(RxD),
   .TxD(TxD),

   .PMD_version(status[8]),
   .mouseEnabled(status[4:3] == 2'd2),
   .PMD32Enabled(status[6:5] == 2'd2),
   .joystickPort({status[7], status[6:5] == 2'd1}),  // 00 = None, x1 = port K3, 1x = port K4
   .audioMode(audioMode),
   .ColorMode(status[2:1]),
   .RomPackType(1), // always SDRAM rom pack
   .ROMPackEject(status[9]),

   .beeper(beeper),
   .MIF85_left_out(MIF85_left),
   .MIF85_right_out(MIF85_right),
   .musica_out(musica_out),
   .led_yellow(LED_YELLOW),
   .led_red(LED_RED),

   .sdram_in(sdram_in),
   .sdram_out(sdram_out),
   .sdram_a(sdram_a),
   .sdram_we(sdram_we),
   .sdram_rd(sdram_rd),
   .sdram_refresh(sdram_refresh),
   .sdram_ready(sdram_ready),
   .sdram_ack(sdram_ack),

   .ioctl_wr(ioctl_wr),
   .ioctl_addr(ioctl_addr),
   .ioctl_dout(ioctl_data),
   .ioctl_download(ioctl_download),
   .ioctl_index(ioctl_index),
   .ioctl_wait(ioctl_wait),
   
   .img_mounted(img_mounted),
   .img_readonly(img_readonly),
   .img_size(img_size),
   .sd_lba(sd_lba),
   .sd_rd(sd_rd),
   .sd_wr(sd_wr),
   .sd_ack(|sd_ack),
   .sd_buff_addr(sd_buff_addr),
   .sd_buff_dout(sd_buff_dout),
   .sd_buff_din(sd_buff_din),
   .sd_buff_wr(sd_buff_wr)
);

assign LED = LED_YELLOW;


//////////////////   AUDIO   //////////////////
wire  [1:0] audioMode = { status[4:3] == 2'd3, status[4:3] == 2'd1 }; // 00 = Beeper, 01 = Beeper + MIF85, 10 = Beeper + Musica
wire        musica    = (audioMode == 2'b10);

sigma_delta_dac #(8) dac_L
(
    .CLK(clk_sys),
    .RESET(reset),
    .DACin((beeper ? 8'hff : 8'h00) | MIF85_left | (musica ? {4{musica_out}} : 8'h00)),
    .DACout(AUDIO_L)
);

sigma_delta_dac #(8) dac_R
(
    .CLK(clk_sys),
    .RESET(reset),
    .DACin((beeper ? 8'hff : 8'h00) | MIF85_right | (musica ? {4{musica_out}} : 8'h00)),
    .DACout(AUDIO_R)
);

//////////////////   VIDEO   //////////////////

wire        hs,vs;

mist_video #(.COLOR_DEPTH(6), .OSD_COLOR(3'd5), .SD_HCNT_WIDTH(10)) mist_video (
    .clk_sys     ( clk_video2x),

    // OSD SPI interface
    .SPI_SCK     ( SPI_SCK    ),
    .SPI_SS3     ( SPI_SS3    ),
    .SPI_DI      ( SPI_DI     ),

    // scanlines (00-none 01-25% 10-50% 11-75%)
    .scanlines   ( 2'b00      ),

    // non-scandoubled pixel clock divider 0 - clk_sys/4, 1 - clk_sys/2
    .ce_divider  ( 3'd5       ),

    // 0 = HVSync 31KHz, 1 = CSync 15KHz
    .scandoubler_disable ( scandoubler_disable ),
    // disable csync without scandoubler
    .no_csync    ( no_csync   ),
    // YPbPr always uses composite sync
    .ypbpr       ( ypbpr      ),
    // Rotate OSD [0] - rotate [1] - left or right
    .rotate      ( 2'b00      ),
    // composite-like blending
    .blend       ( 1'b0       ),

    // video in
    .R           ( PMD_R[5:0] ),
    .G           ( PMD_G[5:0] ),
    .B           ( PMD_B[5:0] ),

    .HSync       ( SR_n      ),
    .VSync       ( SD_n      ),

    // MiST video output signals
    .VGA_R       ( VGA_R      ),
    .VGA_G       ( VGA_G      ),
    .VGA_B       ( VGA_B      ),
    .VGA_VS      ( vs         ),
    .VGA_HS      ( hs         )
);

// Use different alignment of csync @15kHz
wire   cs = ~(~SR_n | ~SD_n);
assign VGA_HS = (~no_csync & scandoubler_disable & ~ypbpr) ? cs : hs;
assign VGA_VS = (~no_csync & scandoubler_disable & ~ypbpr) ? 1'b1 : vs;


endmodule
