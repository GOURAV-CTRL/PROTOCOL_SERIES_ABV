
`timescale 1ns/1ps

module i2c_master #(
  parameter CLK_FREQ = 50_000_000,   // system clock in Hz
  parameter I2C_FREQ = 100_000       // SCL frequency in Hz
)(
  input  wire       clk,
  input  wire       rst_n,

  // user (command) interface
  input  wire       start,           // 1-cycle pulse: begin a transaction
  input  wire       rw,              // 0 = write, 1 = read
  input  wire [6:0] slave_addr,      // 7-bit slave address
  input  wire [7:0] reg_addr,        // register inside the slave
  input  wire [7:0] wdata,           // byte to write (rw = 0)
  output reg  [7:0] rdata,           // byte read back (rw = 1)
  output reg        busy,            // high while a transaction runs
  output reg        done,            // 1-cycle pulse at the end
  output reg        ack_error,       // a NACK was received

  // I2C bus (open-drain)
  inout  wire       scl,
  inout  wire       sda
);

  // ------------------------------------------------------------------
  // quarter-period tick generator
  // ------------------------------------------------------------------
  localparam integer QTR = CLK_FREQ / (I2C_FREQ * 4);   // 125 @ 50 MHz/100 kHz

  reg [15:0] qcnt;
  wire       tick = (qcnt == QTR - 1);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)          qcnt <= 16'd0;
    else if (!busy)      qcnt <= 16'd0;
    else if (tick)       qcnt <= 16'd0;
    else                 qcnt <= qcnt + 16'd1;
  end

  // ------------------------------------------------------------------
  // open-drain bus drivers
  // ------------------------------------------------------------------
  reg scl_r, sda_r;                         // 1 = release, 0 = pull low
  assign scl = scl_r ? 1'bz : 1'b0;
  assign sda = sda_r ? 1'bz : 1'b0;

  wire sda_in = sda;                        // SDA read straight from the bus

  // ------------------------------------------------------------------
  // FSM
  // ------------------------------------------------------------------
  localparam [2:0] S_IDLE   = 3'd0,
                   S_START  = 3'd1,
                   S_TXBYTE = 3'd2,   // send 8 bits
                   S_RXACK  = 3'd3,   // read ACK from the slave
                   S_RXBYTE = 3'd4,   // read 8 bits
                   S_TXNACK = 3'd5,   // master NACK after the last read byte
                   S_RSTART = 3'd6,   // repeated START
                   S_STOP   = 3'd7;

  // which byte of the transaction we are in
  localparam [2:0] ST_ADDR_W = 3'd0,
                   ST_REG    = 3'd1,
                   ST_DATA   = 3'd2,
                   ST_ADDR_R = 3'd3,
                   ST_READ   = 3'd4;

  reg [2:0] state, step;
  reg [1:0] phase;
  reg [2:0] bitcnt;
  reg [7:0] txbyte, rxbyte;
  reg       ack_bit;

  // latched command
  reg       rw_q;
  reg [6:0] addr_q;
  reg [7:0] reg_q, wdata_q;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state     <= S_IDLE;   step   <= ST_ADDR_W;
      phase     <= 2'd0;     bitcnt <= 3'd7;
      scl_r     <= 1'b1;     sda_r  <= 1'b1;
      busy      <= 1'b0;     done   <= 1'b0;   ack_error <= 1'b0;
      txbyte    <= 8'h00;    rxbyte <= 8'h00;  rdata     <= 8'h00;
      ack_bit   <= 1'b1;
      rw_q      <= 1'b0;     addr_q <= 7'h00;  reg_q <= 8'h00; wdata_q <= 8'h00;
    end else begin
      done <= 1'b0;                                   // default: no pulse

      if (state == S_IDLE) begin
        scl_r <= 1'b1;  sda_r <= 1'b1;                // bus idle: both released
        if (start) begin
          rw_q      <= rw;         addr_q  <= slave_addr;
          reg_q     <= reg_addr;   wdata_q <= wdata;
          busy      <= 1'b1;       ack_error <= 1'b0;
          phase     <= 2'd0;       state   <= S_START;
        end
      end else if (tick) begin
        phase <= phase + 2'd1;                        // 0 -> 1 -> 2 -> 3 -> 0

        case (state)
          // ---------------- START: SDA falls while SCL is high ------------
          S_START: case (phase)
            2'd0: begin sda_r <= 1'b1; scl_r <= 1'b1; end
            2'd1: sda_r <= 1'b0;                      // START condition
            2'd2: ;                                   // hold
            2'd3: begin
                    scl_r  <= 1'b0;
                    txbyte <= {addr_q, 1'b0};         // address + W
                    bitcnt <= 3'd7;
                    step   <= ST_ADDR_W;
                    state  <= S_TXBYTE;
                  end
          endcase

          // ---------------- send one byte, MSB first ----------------------
          S_TXBYTE: case (phase)
            2'd0: sda_r <= txbyte[bitcnt];            // change SDA while SCL low
            2'd1: scl_r <= 1'b1;
            2'd2: ;
            2'd3: begin
                    scl_r <= 1'b0;
                    if (bitcnt == 3'd0) state <= S_RXACK;
                    else                bitcnt <= bitcnt - 3'd1;
                  end
          endcase

          // ---------------- 9th clock: slave ACK/NACK ---------------------
          S_RXACK: case (phase)
            2'd0: sda_r <= 1'b1;                      // release SDA
            2'd1: scl_r <= 1'b1;
            2'd2: ack_bit <= sda_in;                  // 0 = ACK, 1 = NACK
            2'd3: begin
                    scl_r <= 1'b0;
                    if (ack_bit) begin                // NACK -> abort
                      ack_error <= 1'b1;
                      state     <= S_STOP;
                    end else begin
                      case (step)
                        ST_ADDR_W: begin
                          txbyte <= reg_q;  bitcnt <= 3'd7;
                          step   <= ST_REG; state  <= S_TXBYTE;
                        end
                        ST_REG: begin
                          if (!rw_q) begin
                            txbyte <= wdata_q; bitcnt <= 3'd7;
                            step   <= ST_DATA; state  <= S_TXBYTE;
                          end else begin
                            state  <= S_RSTART;
                          end
                        end
                        ST_DATA:   state <= S_STOP;
                        ST_ADDR_R: begin
                          bitcnt <= 3'd7;
                          step   <= ST_READ; state <= S_RXBYTE;
                        end
                        default:   state <= S_STOP;
                      endcase
                    end
                  end
          endcase

          // ---------------- receive one byte from the slave ---------------
          S_RXBYTE: case (phase)
            2'd0: sda_r <= 1'b1;                      // keep SDA released
            2'd1: scl_r <= 1'b1;
            2'd2: rxbyte[bitcnt] <= sda_in;           // sample while SCL high
            2'd3: begin
                    scl_r <= 1'b0;
                    if (bitcnt == 3'd0) state <= S_TXNACK;
                    else                bitcnt <= bitcnt - 3'd1;
                  end
          endcase

          // ---------------- master NACK: "no more bytes" ------------------
          S_TXNACK: case (phase)
            2'd0: sda_r <= 1'b1;                      // NACK = leave SDA high
            2'd1: scl_r <= 1'b1;
            2'd2: ;
            2'd3: begin
                    scl_r <= 1'b0;
                    rdata <= rxbyte;
                    state <= S_STOP;
                  end
          endcase

          // ---------------- repeated START --------------------------------
          S_RSTART: case (phase)
            2'd0: sda_r <= 1'b1;                      // SDA high while SCL low
            2'd1: scl_r <= 1'b1;
            2'd2: sda_r <= 1'b0;                      // Sr: SDA falls, SCL high
            2'd3: begin
                    scl_r  <= 1'b0;
                    txbyte <= {addr_q, 1'b1};         // address + R
                    bitcnt <= 3'd7;
                    step   <= ST_ADDR_R;
                    state  <= S_TXBYTE;
                  end
          endcase

          // ---------------- STOP: SDA rises while SCL is high -------------
          S_STOP: case (phase)
            2'd0: sda_r <= 1'b0;
            2'd1: scl_r <= 1'b1;
            2'd2: sda_r <= 1'b1;                      // STOP condition
            2'd3: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= S_IDLE;
                  end
          endcase

          default: state <= S_IDLE;
        endcase
      end
    end
  end

endmodule
