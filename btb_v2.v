//=============================================================
// BTB — Branch Target Buffer
// 64 entries, direct mapped
// Indexed by PC[5:0] (6 bits → 64 entries)
//
// FIX (Control Issue 2): Added valid bit per entry.
// btb_hit is asserted only when the entry has been written
// at least once, preventing use of garbage/zero on cold start.
//=============================================================

module btb (
    input         clk,
    input         reset,

    // Read port — used in IF stage
    input  [5:0]  pc_index,            // PC[5:0] of instruction being fetched
    output [31:0] branch_address_out,  // predicted target address
    output        btb_hit,             // NEW: 1 = this entry is valid

    // Write port — used in EX stage after branch resolves
    input         update_btb,          // 1 = update BTB this cycle
    input  [5:0]  update_index,        // PC[5:0] of resolved branch
    input  [31:0] branch_address_in    // actual target address
);

    reg [31:0] btb_mem   [0:63];
    reg        btb_valid [0:63];    // NEW: one valid bit per entry
    integer i;

    always @(posedge clk) begin
        if (reset) begin
            for (i = 0; i < 64; i = i + 1) begin
                btb_mem[i]   <= 32'd0;
                btb_valid[i] <= 1'b0;   // all entries invalid on reset
            end
        end
        else if (update_btb) begin
            btb_mem[update_index]   <= branch_address_in;
            btb_valid[update_index] <= 1'b1;   // mark entry valid on first write
        end
    end

    assign branch_address_out = btb_mem[pc_index];
    assign btb_hit            = btb_valid[pc_index];   // NEW output

endmodule
