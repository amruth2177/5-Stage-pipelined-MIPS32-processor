//=============================================================
// BHT — Branch History Table
// 64 entries, each a 2-bit saturating counter
// Indexed by PC[5:0] (6 bits → 64 entries)
//
// States:
//   11 = Strongly Taken    (ST)
//   10 = Weakly Taken      (WT)
//   01 = Weakly Not Taken  (WN)
//   00 = Strongly Not Taken(SN)
//
// predict_taken = 1 when counter MSB is 1 (ST or WT)
//=============================================================

module bht (
    input         clk,
    input         reset,

    // Read port — used in IF stage
    input  [5:0]  pc_index,       // PC[5:0] of instruction being fetched
    output        predict_taken,  // 1 = predict branch taken

    // Write port — used in EX stage after branch resolves
    input  [5:0]  update_index,   // PC[5:0] of branch that just resolved
    input         update_en,      // 1 = a branch resolved this cycle
    input         actual_taken    // 1 = branch was actually taken
);

    reg [1:0] bht_mem [0:63];  // 64 x 2-bit saturating counters
    integer i;

    // Initialize all entries to Weakly Taken (10)
    // so the predictor starts with a slight bias toward taken
    always @(posedge clk) begin
        if (reset) begin
            for (i = 0; i < 64; i = i + 1)
                bht_mem[i] <= 2'b01;   // WT = Weakly Taken
        end
        else if (update_en) begin
            if (actual_taken)
                // Saturate at 11 (ST)
                bht_mem[update_index] <= (bht_mem[update_index] == 2'b11)
                                          ? 2'b11
                                          : bht_mem[update_index] + 1;
            else
                // Saturate at 00 (SN)
                bht_mem[update_index] <= (bht_mem[update_index] == 2'b00)
                                          ? 2'b00
                                          : bht_mem[update_index] - 1;
        end
    end

    // Predict taken when MSB = 1 (ST or WT)
    assign predict_taken = bht_mem[pc_index][1];

endmodule