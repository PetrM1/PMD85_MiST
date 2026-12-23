//============================================================================
//
//  PMD 32 floppy disk unit for PMD 85
//
//  State machine replacement of the original unit (8080 CPU + FDC 8272).
//  Disk images are accessed through the MiSTer hps_io block interface.
//
//  Connection:  K3 connector, port A of the interface board 8255 in mode 2
//  Disk image:  80 tracks x 36 sectors x 128 bytes = 368640 bytes (.p32)
//               4 logical sectors (128 B) = 1 physical sector (512 B)
//  Drives:      A: - D: (the original unit had A: and B: only)
//
//  Handshake
//  ---------
//    PMD 32 sends AA, PMD 85 replies AA, then PMD 32 waits for a command.
//    No command within 25 ms -> PMD 32 starts again with AA.
//
//  Commands
//  --------
//    cmd   PMD 85 sends                              PMD 32 replies
//    B     CRC                                       ACK ERR [128 B  CRC]
//    Q, R  sector  track  CRC                        ACK ERR [128 B  CRC]
//    T, W  sector  track  128 B  CRC                 ACK ERR
//    S     sector  track  513 B  CRC                 ACK ERR
//    F     sector  track  CRC                        ACK ERR
//    I     drive  CRC                                ACK ERR
//    *, @  CRC                                       ACK ERR
//
//    B     read boot sector (drive A:, track 0, sector 0)
//    Q, R  read logical sector
//    T, W  write logical sector
//    S     write physical sector (the last of 513 bytes is ignored)
//    F     format track (fill with E5, sector number is ignored)
//    I     select drive and seek to track 0 (only confirmed here)
//    *, @  FAST / SLOW mode (only confirmed here, always writes immediately)
//
//    Not supported: U, C, J (access to RAM of the original unit)
//
//  Parameters
//  ----------
//    sector  bits 7:6 = drive (00 = A:, 10 = B:, 01 = C:, 11 = D:)
//            bits 5:0 = logical sector 0..35
//    track   0..79
//    CRC     XOR of all bytes of the command including the command code,
//            in replies XOR of the 128 data bytes only
//    ACK     33 = command accepted
//            99 = NAK, wrong CRC, nothing follows
//    ERR     00 = OK, 01 = write protected, 03 = read error, 04 = write error
//            data and CRC in [ ] are sent only if ERR = 00
//
//    for more info see pmd85.borik.net
//============================================================================
`default_nettype none

module PMD32
(
   input  wire        clk_sys,       // system clock (18.432MHz)
   input  wire        reset,
   output wire        led,           // disk activity

   // K3 connector
   input  wire  [7:0] d_in,
   output reg   [7:0] d_out,
   output reg         stb_n,        // PC4 (/STB)
   input  wire        ibf,          // PC5 (IBF)
   output reg         ack_n,        // PC6 (/ACK)
   input  wire        obf_n,        // PC7 (/OBF)
   input  wire        mode2_8255,   // 8255 is in mode2 -> we can start
  
   // MiSTer hps_io
   input  wire  [3:0] img_mounted,
   input  wire        img_readonly,
   input  wire [63:0] img_size,
   output reg  [31:0] sd_lba,
   output reg   [3:0] sd_rd,
   output reg   [3:0] sd_wr,
   input  wire        sd_ack,
   input  wire  [8:0] sd_buff_addr,
   input  wire  [7:0] sd_buff_dout,
   output reg   [7:0] sd_buff_din,
   input  wire        sd_buff_wr
);

// ----------- BRAM for sector data ---------------
reg [7:0] sector_ram [0:511];
reg [8:0] fsm_ram_addr;
reg [7:0] fsm_ram_din;
reg       fsm_ram_we;
reg [7:0] fsm_ram_dout;

// for hps_io
always @(posedge clk_sys)
begin
   if (sd_buff_wr)
      sector_ram[sd_buff_addr] <= sd_buff_dout;
   sd_buff_din <= sector_ram[sd_buff_addr];
end

// for PMD 32
always @(posedge clk_sys)
begin
   if (fsm_ram_we)
      sector_ram[fsm_ram_addr] <= fsm_ram_din;
   fsm_ram_dout <= sector_ram[fsm_ram_addr];
end

// small 128 bytes BRAM for PMD85 data (MiSTer has sector size 512 bytes)
reg [7:0] sector_wr_ram [0:127];
reg [6:0] fsm_wr_ram_addr;
reg [7:0] fsm_wr_ram_dout;
always @(posedge clk_sys)
   fsm_wr_ram_dout <= sector_wr_ram[fsm_wr_ram_addr];

localparam [23:0] TIMEOUT_RX = 24'd460_800;    // 25 ms  @18.432MHz
localparam [23:0] TIMEOUT_TX = 24'd9_216_000;  // 500 ms @18.432MHz

localparam [7:0]
   CMD_BOOT   = "B", CMD_READ_Q  = "Q", CMD_READ_R  = "R",
   CMD_FORMAT = "F", CMD_WRITE_T = "T", CMD_WRITE_W = "W",
   CMD_INIT   = "I", CMD_WRITE_PHYS = "S",
   CMD_FAST   = "*", CMD_SLOW    = "@";
   
// ----------- PMD32 states ---------------
localparam [4:0]
   ST_IDLE_CHECK_DRIVE   = 5'd0, // start state - checks for mounted drives
   ST_WAIT_AA_REPLY      = 5'd1, // wait for 0xAA reply from PMD85
   ST_READ_AA_ACK        = 5'd2,
   ST_WAIT_CMD           = 5'd3, // wait for commands
   ST_DECODE_CMD         = 5'd4,
   ST_CHECK_CRC          = 5'd5,
   ST_PARAM_DRIVE        = 5'd6,
   ST_PARAM_SECTOR       = 5'd7,
   ST_PARAM_TRACK        = 5'd8,
   ST_EXECUTE_CMD        = 5'd9,
   ST_FORMAT_FILL        = 5'd10,
   
   // sending/receiving sector 
   ST_TX_SECTOR_START    = 5'd15,
   ST_TX_SECTOR_DATA     = 5'd16,
   ST_TX_WAIT_BRAM       = 5'd17,
   ST_TX_NEXT_BRAM       = 5'd18,
   ST_RX_SECTOR_START    = 5'd19,
   ST_RX_SECTOR_DATA     = 5'd20,
   ST_MODIFY_BUFFER      = 5'd21,
   ST_MODIFY_BUFFER_WAIT = 5'd22,

   // sending/receiving single byte on K3 to/from PMD85
   ST_TX_BYTE_START      = 5'd23,
   ST_TX_BYTE_HOLD       = 5'd24,
   ST_RX_BYTE_WAIT       = 5'd25,
   ST_RX_BYTE_HOLD       = 5'd26,
   ST_RX_BYTE_DONE       = 5'd27,

   // HPS IO read/write
   ST_HPS_READ_REQ       = 5'd28,
   ST_HPS_READ_WAIT      = 5'd29,
   ST_HPS_WRITE_REQ      = 5'd30,
   ST_HPS_WRITE_WAIT     = 5'd31;

   
reg   [7:0] tx_data;
reg   [7:0] rx_data;
reg   [4:0] next_state;
reg   [4:0] state;
reg   [7:0] cmd;
reg   [1:0] drive;          // 00=A:, 01=B:, 10=C:, 11=D:
reg   [5:0] sector;         // 0..63
reg   [7:0] track;          // 0..255
reg   [7:0] crc_reg;        // CRC calculation
reg   [9:0] byte_cnt;       // byte counter (0..513)
reg  [23:0] timeout_cnt;    // timeout counter

wire [15:0] linear_sec = (track * 16'd36) + sector;
wire [13:0] calc_lba   = linear_sec[15:2]; // divided by 4
wire  [1:0] sec_offset = linear_sec[1:0];  // remainder (0..3)

reg   [3:0] mounted_drives;
reg   [3:0] readonly_drives;
reg         sd_ack_d;
wire        sd_ack_rise = ~sd_ack_d &  sd_ack; // HPS transfer starts
wire        sd_ack_fall =  sd_ack_d & ~sd_ack; // HPS transfer ends

reg  [20:0] led_cnt;        // ~114 ms @18.432MHz
assign led = (led_cnt != 0);

always @(posedge clk_sys)
begin
   if (reset || ~mode2_8255)
      led_cnt <= 21'd0;
   else if ((|sd_rd) || (|sd_wr) || sd_ack)
      led_cnt <= 21'h1FFFFF;
   else if (led_cnt != 0)
      led_cnt <= led_cnt - 1'b1;
end

always @(posedge clk_sys)
begin
   sd_ack_d <= sd_ack;
   if (img_mounted[0]) mounted_drives[0] <= (img_size != 0);
   if (img_mounted[1]) mounted_drives[1] <= (img_size != 0);
   if (img_mounted[2]) mounted_drives[2] <= (img_size != 0);
   if (img_mounted[3]) mounted_drives[3] <= (img_size != 0);

   if (img_mounted[0]) readonly_drives[0] <= img_readonly;
   if (img_mounted[1]) readonly_drives[1] <= img_readonly;
   if (img_mounted[2]) readonly_drives[2] <= img_readonly;
   if (img_mounted[3]) readonly_drives[3] <= img_readonly;

   if (reset || ~mode2_8255) 
   begin
      state          <= ST_IDLE_CHECK_DRIVE;
      ack_n          <= 1'b1;
      stb_n          <= 1'b1;
      sd_rd          <= 4'd0;
      sd_wr          <= 4'd0;
      crc_reg        <= 8'd0;
      byte_cnt       <= 10'd0;
      fsm_ram_we     <= 1'b0;
      timeout_cnt    <= TIMEOUT_RX;
   end
   else 
   begin
      case (state)
      
         // --------------- TX/RX 1 byte to/from PMD85 states ---------------
         ST_TX_BYTE_START: // send 1 byte to PMD85
         begin
            if (!ibf)
            begin
               d_out     <= tx_data;
               stb_n     <= 1'b0;
               crc_reg   <= crc_reg ^ tx_data;
               state     <= ST_TX_BYTE_HOLD;
            end else if (timeout_cnt == 0)
               state <= ST_IDLE_CHECK_DRIVE;
            else
               timeout_cnt <= timeout_cnt - 1'b1;
         end

         ST_TX_BYTE_HOLD: 
         begin
            if (ibf)
            begin
               timeout_cnt <= TIMEOUT_TX;
               stb_n       <= 1'b1;
               state       <= next_state;
            end
         end

         ST_RX_BYTE_WAIT: // receive 1 byte from PMD85 
         begin
            fsm_ram_we     <= 1'b0;  // end of the BRAM write started in ST_RX_SECTOR_DATA
            if (!obf_n)
            begin
               ack_n       <= 1'b0;
               state       <= ST_RX_BYTE_HOLD;
            end else if (timeout_cnt == 0)
               state       <= ST_IDLE_CHECK_DRIVE;
            else
               timeout_cnt <= timeout_cnt - 1'b1;
         end

         ST_RX_BYTE_HOLD: 
         begin
            if (obf_n)
            begin
               rx_data <= d_in;
               crc_reg <= crc_reg ^ d_in;
               ack_n   <= 1'b1;
               state   <= ST_RX_BYTE_DONE;
            end
         end

         ST_RX_BYTE_DONE: 
         begin
            if (obf_n)
            begin
               timeout_cnt <= TIMEOUT_RX;
               state       <= next_state;
            end
         end

         // --------------- TX/RX 1 sector to/from PMD85 states ---------------
         ST_TX_SECTOR_START:  // send 128 bytes sector to PMD85
         begin
            tx_data      <= 8'h00;
            byte_cnt     <= 10'd0;
            crc_reg      <= 8'h00;
            fsm_ram_addr <= {sec_offset, 7'd0};
            next_state   <= ST_TX_SECTOR_DATA;
            state        <= ST_TX_BYTE_START;
         end

         ST_TX_WAIT_BRAM: 
         begin
            state <= ST_TX_SECTOR_DATA;
         end

         ST_TX_SECTOR_DATA: 
         begin
            tx_data <= fsm_ram_dout;
            if (byte_cnt == 10'd128)
            begin
               tx_data      <= crc_reg;
               next_state   <= ST_WAIT_CMD;
            end else 
            begin
               byte_cnt   <= byte_cnt + 1'b1;
               next_state <= ST_TX_NEXT_BRAM;
            end
            state <= ST_TX_BYTE_START;
         end

         ST_TX_NEXT_BRAM: 
         begin
            fsm_ram_addr <= {sec_offset, byte_cnt[6:0]};
            state        <= ST_TX_WAIT_BRAM;
         end
         
         ST_RX_SECTOR_START:  // receive 128 bytes (T, W) or 513 bytes (S) from PMD85
         begin
            byte_cnt     <= 10'd0;
            next_state   <= ST_RX_SECTOR_DATA;
            state        <= ST_RX_BYTE_WAIT;
         end

         ST_RX_SECTOR_DATA: 
         begin
            state        <= ST_RX_BYTE_WAIT;
            byte_cnt     <= byte_cnt + 1'b1;
            if (cmd == CMD_WRITE_PHYS)  // S
            begin
               fsm_ram_addr <= byte_cnt[8:0];
               fsm_ram_din  <= rx_data;
               fsm_ram_we   <= ~byte_cnt[9]; // original firmware expects 513 bytes, the last one is not stored
               next_state   <= (byte_cnt == 10'd512) ? ST_CHECK_CRC : ST_RX_SECTOR_DATA;
            end
            else
            begin
               sector_wr_ram[byte_cnt[6:0]] <= rx_data;
               next_state   <= (byte_cnt == 10'd127) ? ST_CHECK_CRC : ST_RX_SECTOR_DATA;
            end
         end

         // --------------- TX/RX to/from HPS states --------------------------
         ST_HPS_READ_REQ:
         begin
            if (!mounted_drives[drive] || sector >= 6'd36 || track >= 8'd80)
            begin
               tx_data    <= 8'h03;             // read error
               next_state <= ST_WAIT_CMD;
               state      <= ST_TX_BYTE_START;
            end
            else if (!sd_ack)
            begin
               sd_lba          <= {18'd0, calc_lba};
               sd_rd[drive]    <= 1'b1;
               fsm_wr_ram_addr <= 7'd0;
               state           <= ST_HPS_READ_WAIT;
            end
         end

         ST_HPS_READ_WAIT:
         begin
            if (sd_ack_rise)
               sd_rd[drive] <= 1'b0;
               
            if (sd_ack_fall) 
            begin
               byte_cnt <= 10'd0;
               if ((cmd == CMD_WRITE_T) || (cmd == CMD_WRITE_W))  // T, W
                  state <= ST_MODIFY_BUFFER;
               else
                  state <= ST_TX_SECTOR_START;
            end
         end

         ST_MODIFY_BUFFER:  // write changes 128 byte sector into 512 byte sector
         begin
            fsm_ram_addr    <= {sec_offset, byte_cnt[6:0]};
            fsm_ram_din     <= fsm_wr_ram_dout;
            fsm_ram_we      <= 1'b1;
            byte_cnt        <= byte_cnt + 1'b1;
            fsm_wr_ram_addr <= byte_cnt[6:0] + 1'b1;
            state           <= ST_MODIFY_BUFFER_WAIT;
         end

         ST_MODIFY_BUFFER_WAIT:
         begin
            fsm_ram_we   <= 1'b0;
            state        <= ST_MODIFY_BUFFER;
            if (byte_cnt == 10'd128) 
               state     <= ST_HPS_WRITE_REQ;
         end

         ST_FORMAT_FILL:  // 512 x E5 fill
         begin
            fsm_ram_addr <= fsm_ram_addr + 1'b1;
            if (fsm_ram_addr == 9'd511)
            begin
               fsm_ram_we <= 1'b0;
               state      <= ST_HPS_WRITE_REQ;
            end
         end

         ST_HPS_WRITE_REQ:
         begin
            if (!sd_ack)
            begin
               sd_lba        <= {18'd0, calc_lba};
               sd_wr[drive]  <= 1'b1;
               state         <= ST_HPS_WRITE_WAIT;
            end
         end

         ST_HPS_WRITE_WAIT: 
         begin
            if (sd_ack_rise)
               sd_wr[drive] <= 1'b0;

            if (sd_ack_fall) 
            begin
               if ((cmd == CMD_FORMAT) && (sector != 6'd32))
               begin
                  sector <= sector + 6'd4;
                  state  <= ST_HPS_WRITE_REQ;
               end
               else
               begin
                  tx_data      <= 8'h00;        // OK
                  next_state   <= ST_WAIT_CMD;
                  state        <= ST_TX_BYTE_START;
               end
            end
         end


         // ---------------------- PMD32 states ----------------------------
         ST_IDLE_CHECK_DRIVE: 
         begin
            stb_n <= 1'b1;
            ack_n <= 1'b1;
            if ((|mounted_drives) && !ibf) 
            begin
               tx_data    <= 8'hAA;   // Hello byte 0xAA
               state      <= ST_TX_BYTE_START;
               next_state <= ST_WAIT_AA_REPLY;
            end
         end

         ST_WAIT_AA_REPLY:
         begin
            next_state <= ST_READ_AA_ACK;
            if (!obf_n)
               state <= ST_RX_BYTE_WAIT;
            else if (ibf)
               timeout_cnt <= TIMEOUT_RX;
            else if (timeout_cnt == 0)
               state <= ST_IDLE_CHECK_DRIVE;
            else
               timeout_cnt <= timeout_cnt - 1'b1;
         end

         ST_READ_AA_ACK: 
         begin
            if (rx_data == 8'hAA)
               state      <= ST_WAIT_CMD;
            else
               state <= ST_IDLE_CHECK_DRIVE;
         end

         ST_WAIT_CMD: 
         begin
            crc_reg     <= 8'h00;
            timeout_cnt <= TIMEOUT_RX;
            next_state  <= ST_DECODE_CMD;
            state       <= ST_RX_BYTE_WAIT;
         end

         ST_DECODE_CMD:
         begin
            cmd <= rx_data;
            state <= ST_RX_BYTE_WAIT;

            case (rx_data)
               CMD_BOOT, CMD_FAST, CMD_SLOW:             // B, *, @
                  next_state <= ST_CHECK_CRC;
                  
               CMD_INIT:                                 // I
                  next_state <= ST_PARAM_DRIVE;
                  
               CMD_READ_Q, CMD_READ_R, CMD_WRITE_T, 
               CMD_WRITE_W, CMD_FORMAT, CMD_WRITE_PHYS:  // Q, R, T, W, F, S
                  next_state <= ST_PARAM_SECTOR;
                  
               8'hAA:   
                  state <= ST_WAIT_CMD;                  // no response
                  
               default: 
                  state <= ST_IDLE_CHECK_DRIVE;
            endcase
         end
         
         ST_PARAM_DRIVE:
         begin
            next_state <= ST_CHECK_CRC;     // ignore drive id for I command
            state      <= ST_RX_BYTE_WAIT;
         end

         ST_PARAM_SECTOR:
         begin
            drive      <= {rx_data[6], rx_data[7]};
            sector     <= rx_data[5:0];
            next_state <= ST_PARAM_TRACK;
            state      <= ST_RX_BYTE_WAIT;
         end

         ST_PARAM_TRACK:
         begin
            track      <= rx_data;
            next_state <= ST_CHECK_CRC;
            state      <= ST_RX_BYTE_WAIT;
            if ((cmd == CMD_WRITE_T) || (cmd == CMD_WRITE_W) || (cmd == CMD_WRITE_PHYS)) // T, W, S
               state <= ST_RX_SECTOR_START;
         end

         ST_CHECK_CRC:
         begin
            state <= ST_TX_BYTE_START;
            if (crc_reg == 8'h00)
            begin
               tx_data    <= 8'h33;          // ACK
               next_state <= ST_EXECUTE_CMD;
            end
            else
            begin
               tx_data    <= 8'h99;          // NAK
               next_state <= ST_WAIT_CMD;
            end
         end

         ST_EXECUTE_CMD:
         begin
            case (cmd)

               CMD_BOOT:                             // 'B' - read boot sector
               begin
                  drive      <= 2'd0;
                  track      <= 8'd0;
                  sector     <= 6'd0;
                  state      <= ST_HPS_READ_REQ;
               end

               CMD_READ_Q, CMD_READ_R:               // Q, R - read sector
                  state <= ST_HPS_READ_REQ;

               CMD_FORMAT:                           // F - format track
               begin
                  next_state <= ST_WAIT_CMD;
                  state      <= ST_TX_BYTE_START;
                  if (!mounted_drives[drive] || track >= 8'd80)
                     tx_data <= 8'h04;               // write error
                  else if (readonly_drives[drive])
                     tx_data <= 8'h01;
                  else
                  begin
                     sector       <= 6'd0;
                     fsm_ram_addr <= 9'd0;
                     fsm_ram_din  <= 8'hE5;
                     fsm_ram_we   <= 1'b1;
                     state        <= ST_FORMAT_FILL;
                  end
               end

               CMD_WRITE_PHYS:                        // S - write 512 byte sector from PMD85 to floppy
               begin
                  next_state <= ST_WAIT_CMD;
                  state      <= ST_TX_BYTE_START;
                  if (!mounted_drives[drive] || sector >= 6'd36 || track >= 8'd80)
                     tx_data <= 8'h04;                // write error
                  else if (readonly_drives[drive])
                     tx_data <= 8'h01;
                  else
                     state   <= ST_HPS_WRITE_REQ;
               end

               CMD_WRITE_T, CMD_WRITE_W:              // T, W - write 128 byte sector from PMD85 to floppy (read 512 byte sector from SD first!)
               begin
                  if (mounted_drives[drive] && readonly_drives[drive])
                  begin
                     tx_data    <= 8'h01;             // write protected
                     next_state <= ST_WAIT_CMD;
                     state      <= ST_TX_BYTE_START;
                  end
                  else
                     state <= ST_HPS_READ_REQ;
               end

               CMD_INIT, CMD_FAST, CMD_SLOW:          // I, *, @
               begin
                  tx_data    <= 8'h00;
                  next_state <= ST_WAIT_CMD;
                  state      <= ST_TX_BYTE_START;
               end

               default: 
                  state <= ST_IDLE_CHECK_DRIVE;
            endcase
         end

         default:
            state <= ST_IDLE_CHECK_DRIVE;

      endcase
   end
end

endmodule //PMD32