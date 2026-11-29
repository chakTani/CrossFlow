`timescale 1ns / 1ps
//==============================================================================
// Module  : traffic_parser
// Project : CrossFlow - FPGA adaptive traffic intersection management
// Target  : Verilog-2001, Xilinx Vivado 2018.2
//
// Purpose : Receives bytes from uart_receiver, validates a 4-byte packet and
//           extracts traffic density + emergency information.
//
// Packet  : Byte 1 = 8'hA5 header
//           Byte 2 = {N[1:0], S[1:0], E[1:0], W[1:0]} density
//           Byte 3 = {emerg_valid, emerg_dir[1:0], 5'b00000} emergency
//           Byte 4 = Byte 2 ^ Byte 3 checksum
//
// Notes   : * All four bytes are always consumed before a packet is judged,
//             so the FSM stays byte-aligned after a rejected packet.
//           * Outputs only change after a fully valid packet.
//           * emergency_valid is held until emergency_ready is sampled high
//             while emergency_valid is high (valid/ready handshake).
//           * emergency_overflow is sticky and cleared only by reset.
//==============================================================================
module traffic_parser (
    input  wire       clk,
    input  wire       reset,             // synchronous, active-high
    input  wire [7:0] data_in,
    input  wire       data_valid,        // one-cycle pulse from UART receiver
    input  wire       emergency_ready,   // handshake from emergency manager

    output reg  [1:0] north_density,
    output reg  [1:0] south_density,
    output reg  [1:0] east_density,
    output reg  [1:0] west_density,
    output reg        density_update,    // one-clock pulse after valid packet

    output reg        emergency_valid,   // held until emergency_ready
    output reg  [1:0] emergency_direction,
    output reg        emergency_overflow // sticky, cleared only by reset
);

    //--------------------------------------------------------------------------
    // Constants / state encoding
    //--------------------------------------------------------------------------
    localparam [7:0] HEADER      = 8'hA5;

    localparam [1:0] S_HEADER    = 2'd0;  // wait for 8'hA5
    localparam [1:0] S_DENSITY   = 2'd1;  // capture density byte
    localparam [1:0] S_EMERGENCY = 2'd2;  // capture emergency byte
    localparam [1:0] S_CHECKSUM  = 2'd3;  // compare checksum, commit/reject

    reg [1:0] state;
    reg [7:0] density_byte;
    reg [7:0] emergency_byte;

    //--------------------------------------------------------------------------
    // Combinational validation (meaningful in S_CHECKSUM, data_in = byte 4)
    //--------------------------------------------------------------------------
    wire checksum_ok = (data_in == (density_byte ^ emergency_byte));
    wire reserved_ok = (emergency_byte[4:0] == 5'b00000);
    wire packet_ok   = checksum_ok & reserved_ok;

    // Pending emergency is being consumed on this clock edge
    wire emergency_accept = emergency_valid & emergency_ready;

    //--------------------------------------------------------------------------
    // FSM + datapath (single clocked block, non-blocking assignments only)
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (reset) begin
            state               <= S_HEADER;
            density_byte        <= 8'h00;
            emergency_byte      <= 8'h00;
            north_density       <= 2'b00;
            south_density       <= 2'b00;
            east_density        <= 2'b00;
            west_density        <= 2'b00;
            density_update      <= 1'b0;
            emergency_valid     <= 1'b0;
            emergency_direction <= 2'b00;
            emergency_overflow  <= 1'b0;
        end else begin
            // Defaults (may be overridden below; last assignment wins)
            density_update <= 1'b0;                 // one-cycle pulse
            if (emergency_accept)
                emergency_valid <= 1'b0;            // handshake complete

            if (data_valid) begin
                case (state)
                    //------------------------------------------------------
                    S_HEADER: begin
                        if (data_in == HEADER)
                            state <= S_DENSITY;
                        // else: ignore byte, keep waiting
                    end
                    //------------------------------------------------------
                    S_DENSITY: begin
                        density_byte <= data_in;
                        state        <= S_EMERGENCY;
                    end
                    //------------------------------------------------------
                    S_EMERGENCY: begin
                        emergency_byte <= data_in;
                        state          <= S_CHECKSUM;
                    end
                    //------------------------------------------------------
                    S_CHECKSUM: begin
                        state <= S_HEADER;          // always re-arm

                        if (packet_ok) begin
                            north_density  <= density_byte[7:6];
                            south_density  <= density_byte[5:4];
                            east_density   <= density_byte[3:2];
                            west_density   <= density_byte[1:0];
                            density_update <= 1'b1;

                            if (emergency_byte[7]) begin
                                if (!emergency_valid || emergency_accept) begin
                                    // Free slot (or being freed this cycle)
                                    emergency_valid     <= 1'b1;
                                    emergency_direction <= emergency_byte[6:5];
                                end else begin
                                    // Pending and not being consumed:
                                    // keep the original, flag the overflow
                                    emergency_overflow <= 1'b1;
                                end
                            end
                        end
                        // else: bad checksum / reserved bits -> discard
                    end
                    //------------------------------------------------------
                    default: begin
                        state <= S_HEADER;
                    end
                endcase
            end
        end
    end

endmodule