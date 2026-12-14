
`timescale 1ns/1ps

module i2c_slave #(
  parameter [6:0] SLAVE_ADDR = 7'h50
)(
  input  wire clk,
  input  wire rst_n,
  input  wire scl,
  inout  wire sda
);

  // ------------------------------------------------------------------
  // edge / condition detection
  // scl_p / sda_p hold the bus values from the previous clock
  // ------------------------------------------------------------------
  reg scl_p, sda_p;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      scl_p <= 1'b1;
      sda_p <= 1'b1;
    end else begin
      scl_p <= scl;
      sda_p <= sda;
    end
  end

  wire scl_s = scl, sda_s = sda;                   // current bus values

  wire scl_rise  =  scl_s & ~scl_p;
  wire scl_fall  = ~scl_s &  scl_p;
  wire start_det =  scl_s &  scl_p &  sda_p & ~sda_s;  // SDA falls, SCL high
  wire stop_det  =  scl_s &  scl_p & ~sda_p &  sda_s;  // SDA rises, SCL high

  // ------------------------------------------------------------------
  // open-drain SDA driver
  // ------------------------------------------------------------------
  reg sda_oe;                                        // 1 = pull SDA low
  assign sda = sda_oe ? 1'b0 : 1'bz; //switch on → 0   switch off → let go (z), pull-up makes 1
//On I2C, a device is never allowed to drive a 1. 
//It can only pull the line low or let go of it. 
//If the slave drove a hard 1 
//while the master pulled low, 
//they'd short together. So the slave controls the switch, not the voltage.
  // ------------------------------------------------------------------
  // register file
  // ------------------------------------------------------------------
  reg [7:0] mem [0:15];
  reg [3:0] ptr;

  // ------------------------------------------------------------------
  // FSM
  // ------------------------------------------------------------------
  localparam [2:0] S_IDLE    = 3'd0,
                   S_ADDR    = 3'd1,   // receive ADDR + R/W
                   S_ACK_ADR = 3'd2,   // drive ACK for the address
                   S_RX      = 3'd3,   // receive a byte (reg pointer or data)
                   S_ACK_RX  = 3'd4,   // drive ACK for a received byte
                   S_TX      = 3'd5,   // send a byte to the master
                   S_TX_ACK  = 3'd6;   // read master's ACK/NACK

  reg [2:0] state;
  reg [7:0] shreg;
  reg [3:0] bitcnt;
  reg       rw;
  reg       first_byte;               // next received byte is the pointer
  reg       master_ack;

  integer i;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state      <= S_IDLE;
      shreg      <= 8'h00;   bitcnt     <= 4'd0;
      rw         <= 1'b0;    first_byte <= 1'b1;
      master_ack <= 1'b0;    sda_oe     <= 1'b0;
      ptr        <= 4'd0;
      for (i = 0; i < 16; i = i + 1) mem[i] <= 8'h00;
    end
    else if (start_det) begin                // START or repeated START
      state      <= S_ADDR;
      bitcnt     <= 4'd0;
      first_byte <= 1'b1;
      sda_oe     <= 1'b0;
    end
    else if (stop_det) begin                 // STOP: back to idle
      state  <= S_IDLE;
      sda_oe <= 1'b0;
    end
    else begin
      case (state)
        S_IDLE: sda_oe <= 1'b0;

        // ---- shift in 7-bit address + R/W, then ACK if it matches ----
        S_ADDR: begin
          if (scl_rise) begin
            shreg  <= {shreg[6:0], sda_s};
            bitcnt <= bitcnt + 4'd1;
          end else if (scl_fall && bitcnt == 4'd8) begin
            if (shreg[7:1] == SLAVE_ADDR) begin
              rw     <= shreg[0];
              sda_oe <= 1'b1;                     // ACK
              state  <= S_ACK_ADR;
            end else begin
              state  <= S_IDLE;                   // not for us: stay quiet
            end
          end
        end

        // ---- end of the ACK clock: start RX or TX ----
        S_ACK_ADR: begin
          if (scl_fall) begin
            bitcnt <= 4'd0;
            if (rw) begin
              shreg  <= mem[ptr];
              sda_oe <= ~mem[ptr][7];             // first bit, MSB
              state  <= S_TX;
            end else begin
              sda_oe <= 1'b0;
              state  <= S_RX;
            end
          end
        end

        // ---- receive a byte from the master ----
        S_RX: begin
          if (scl_rise) begin
            shreg  <= {shreg[6:0], sda_s};
            bitcnt <= bitcnt + 4'd1;
          end else if (scl_fall && bitcnt == 4'd8) begin
            sda_oe <= 1'b1;                       // ACK
            if (first_byte) begin
              ptr        <= shreg[3:0];           // register pointer
              first_byte <= 1'b0;
            end else begin
              mem[ptr]   <= shreg;                // data write
              ptr        <= ptr + 4'd1;
            end
            state <= S_ACK_RX;
          end
        end

        S_ACK_RX: begin
          if (scl_fall) begin
            sda_oe <= 1'b0;                       // release after ACK
            bitcnt <= 4'd0;
            state  <= S_RX;
          end
        end

        // ---- send a byte to the master: change SDA on SCL falling edge ----
        S_TX: begin
          if (scl_fall) begin
            if (bitcnt == 4'd7) begin
              sda_oe <= 1'b0;                     // release for master ACK
              state  <= S_TX_ACK;
            end else begin
              shreg  <= {shreg[6:0], 1'b0};
              sda_oe <= ~shreg[6];                // next bit
              bitcnt <= bitcnt + 4'd1;
            end
          end
        end

        // ---- master ACK = send another byte, NACK = finished ----
        S_TX_ACK: begin
          if (scl_rise)
            master_ack <= ~sda_s;
          else if (scl_fall) begin
            ptr <= ptr + 4'd1;
            if (master_ack) begin
              shreg  <= mem[ptr + 4'd1];
              sda_oe <= ~mem[ptr + 4'd1][7];
              bitcnt <= 4'd0;
              state  <= S_TX;
            end else begin
              sda_oe <= 1'b0;
              state  <= S_IDLE;                   // wait for STOP
            end
          end
        end

        default: state <= S_IDLE;
      endcase
    end
  end

endmodule
