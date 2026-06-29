`timescale 1ns/1ps

//=============================================================
// Targeted testbench — pipe_MIPS32_fixed
// BHT initial state: 2'b01 = Weakly Not-Taken (WN)
// predict_taken = MSB = 0  →  all branches predicted NOT-taken initially
//=============================================================

module tb_targeted;

    reg clk, reset;
    pipe_MIPS32 uut (.clk(clk), .reset(reset));

    initial clk = 0;
    always #5 clk = ~clk;

    parameter ADD   = 6'b000000, SUB   = 6'b000001,
              AND   = 6'b000010, OR    = 6'b000011,
              SLT   = 6'b000100, MUL   = 6'b000101,
              HLT   = 6'b111111, LW    = 6'b001000,
              SW    = 6'b001001, ADDI  = 6'b001010,
              SUBI  = 6'b001011, SLTI  = 6'b001100,
              BNEQZ = 6'b001101, BEQZ  = 6'b001110;

    function [31:0] R_type;
        input [5:0] op; input [4:0] rs, rt, rd;
        R_type = {op, rs, rt, rd, 11'd0};
    endfunction

    function [31:0] I_type;
        input [5:0] op; input [4:0] rs, rt; input [15:0] imm;
        I_type = {op, rs, rt, imm};
    endfunction

    wire [31:0] NOP_INSTR = I_type(ADDI, 5'd0, 5'd0, 16'd0);

    integer pass_count, fail_count, i;

    task check;
        input [63:0] got, expected;
        input [200:0] name;
        begin
            if (got === expected) begin
                $display("  PASS | %s | got=%0d expected=%0d", name, got, expected);
                pass_count = pass_count + 1;
            end else begin
                $display("  FAIL | %s | got=%0d expected=%0d", name, got, expected);
                fail_count = fail_count + 1;
            end
        end
    endtask

    task begin_test;
        begin
            reset = 1;
            @(negedge clk);
            for (i = 0; i < 32;   i = i+1) uut.Reg[i]  = 32'd0;
            for (i = 0; i < 1024; i = i+1) uut.IMem[i] = NOP_INSTR;
            for (i = 0; i < 1024; i = i+1) uut.DMem[i] = 32'd0;
        end
    endtask

    task run_test;
        integer j;
        begin
            @(posedge clk); #1;
            @(posedge clk); #1;
            reset = 0;
            for (j = 0; j < 100; j = j+1) begin
                @(posedge clk); #1;
                if (uut.HALTED) j = 100;
            end
            #2;
        end
    endtask

    initial begin
        $dumpfile("tb_targeted.vcd");
        $dumpvars(0, tb_targeted);
        pass_count = 0; fail_count = 0;
        reset = 1; #20;

        //==========================================================
        // TC_SW: Branch TAKEN, predict NOT-taken (WN initial state)
        //        → mispredict → flush fires
        //        Wrong-path SW at IMem[1] must NOT write DMem[50]
        //        (flush_kill delayed by 1 cycle catches it in EX/MEM)
        //
        //   IMem[0]: BEQZ R1, +2    R1=0 → taken → target = NPC+2 = 3
        //   IMem[1]: SW  R3,0(R2)   WRONG PATH → flush_kill must suppress
        //   IMem[2]: NOP            WRONG PATH
        //   IMem[3]: ADDI R10,R0,77 correct target → R10=77
        //   IMem[4]: NOP
        //   IMem[5]: NOP
        //   IMem[6]: HLT
        //==========================================================
        $display("\n--- TC_SW: Wrong-path STORE must not write memory ---");
        begin_test;
        uut.Reg[1]   = 0;    // R1==0 → BEQZ taken
        uut.Reg[2]   = 50;   // SW base address
        uut.Reg[3]   = 999;  // poison — must NOT reach DMem[50]
        uut.DMem[50] = 0;

        uut.IMem[0] = I_type(BEQZ, 5'd1, 5'd0, 16'd2);
        uut.IMem[1] = I_type(SW,   5'd2, 5'd3, 16'd0);   // WRONG PATH
        uut.IMem[2] = NOP_INSTR;                          // WRONG PATH
        uut.IMem[3] = I_type(ADDI, 5'd0, 5'd10, 16'd77);
        uut.IMem[4] = NOP_INSTR;
        uut.IMem[5] = NOP_INSTR;
        uut.IMem[6] = {HLT, 26'd0};
        run_test;
        check(uut.DMem[50],  0, "TC_SW  DMem[50]=0  (SW killed)     ");
        check(uut.Reg[10],  77, "TC_SW  R10=77      (correct path)  ");

        //==========================================================
        // TC_SW_NT: Branch NOT taken, predict NOT-taken → no mispredict
        //           SW at IMem[1] is on the CORRECT sequential path → MUST write
        //           IMem[3] is the branch target — place HLT at IMem[2] so
        //           execution stops BEFORE reaching IMem[3] sequentially.
        //
        //   IMem[0]: BEQZ R1, +2    R1=5 → NOT taken → fall to IMem[1]
        //   IMem[1]: SW  R3,0(R2)   CORRECT PATH → DMem[60]=888
        //   IMem[2]: HLT            stop here — prevents IMem[3] from running
        //   IMem[3]: ADDI R10,R0,55 branch target (unreachable in this run)
        //   IMem[4]: NOP
        //   IMem[5]: HLT
        //
        // Expected: DMem[60]==888, R10==0
        //==========================================================
        $display("\n--- TC_SW_NT: Correct-path STORE must write memory ---");
        begin_test;
        uut.Reg[1]   = 5;    // R1!=0 → BEQZ NOT taken
        uut.Reg[2]   = 60;
        uut.Reg[3]   = 888;
        uut.DMem[60] = 0;

        uut.IMem[0] = I_type(BEQZ, 5'd1, 5'd0, 16'd2);
        uut.IMem[1] = I_type(SW,   5'd2, 5'd3, 16'd0);   // CORRECT PATH
        uut.IMem[2] = {HLT, 26'd0};                       // stop before IMem[3]
        uut.IMem[3] = I_type(ADDI, 5'd0, 5'd10, 16'd55); // unreachable
        uut.IMem[4] = NOP_INSTR;
        uut.IMem[5] = {HLT, 26'd0};
        run_test;
        check(uut.DMem[60], 888, "TC_SW_NT DMem[60]=888 (SW correct path)  ");
        check(uut.Reg[10],    0, "TC_SW_NT R10=0        (target unreachable)");

        //==========================================================
        // TC_HLT: Branch TAKEN, predict NOT-taken → mispredict → flush
        //         Wrong-path HLT at IMem[1] must NOT stop the processor
        //         Correct path ADDI R5=42 must execute, then real HLT stops.
        //
        //   IMem[0]: BEQZ R1,+2   R1=0 → taken → target=3
        //   IMem[1]: HLT          WRONG PATH — must be flushed
        //   IMem[2]: NOP          WRONG PATH
        //   IMem[3]: ADDI R5,R0,42
        //   IMem[4]: NOP
        //   IMem[5]: NOP
        //   IMem[6]: HLT          real halt
        //==========================================================
        $display("\n--- TC_HLT: Wrong-path HLT must not stop processor ---");
        begin_test;
        uut.Reg[1] = 0;

        uut.IMem[0] = I_type(BEQZ, 5'd1, 5'd0, 16'd2);
        uut.IMem[1] = {HLT, 26'd0};                        // WRONG PATH
        uut.IMem[2] = NOP_INSTR;                           // WRONG PATH
        uut.IMem[3] = I_type(ADDI, 5'd0, 5'd5, 16'd42);
        uut.IMem[4] = NOP_INSTR;
        uut.IMem[5] = NOP_INSTR;
        uut.IMem[6] = {HLT, 26'd0};
        run_test;
        check(uut.Reg[5],  42, "TC_HLT  R5=42    (correct path after flush)");
        check(uut.HALTED,   1, "TC_HLT  HALTED=1 (real HLT executed)       ");

        //==========================================================
        // TC_HLT2: BNEQZ version of wrong-path HLT
        //
        //   IMem[0]: BNEQZ R1,+2  R1=7 → taken → target=3
        //   IMem[1]: HLT          WRONG PATH
        //   IMem[2]: NOP          WRONG PATH
        //   IMem[3]: ADDI R6,R0,99
        //   IMem[4]: NOP
        //   IMem[5]: NOP
        //   IMem[6]: HLT
        //==========================================================
        $display("\n--- TC_HLT2: BNEQZ wrong-path HLT ---");
        begin_test;
        uut.Reg[1] = 7;

        uut.IMem[0] = I_type(BNEQZ, 5'd1, 5'd0, 16'd2);
        uut.IMem[1] = {HLT, 26'd0};                        // WRONG PATH
        uut.IMem[2] = NOP_INSTR;                           // WRONG PATH
        uut.IMem[3] = I_type(ADDI, 5'd0, 5'd6, 16'd99);
        uut.IMem[4] = NOP_INSTR;
        uut.IMem[5] = NOP_INSTR;
        uut.IMem[6] = {HLT, 26'd0};
        run_test;
        check(uut.Reg[6],  99, "TC_HLT2 R6=99    (correct path)  ");
        check(uut.HALTED,   1, "TC_HLT2 HALTED=1 (real HLT)      ");

        //==========================================================
        // TC_LOOP: 3-iteration countdown loop
        // BHT starts WN (predict not-taken) → first pass mispredicts.
        // After two taken updates: WN→WT→ST, predictor learns taken.
        //
        //   IMem[0]: ADDI R2,R2,10    R2 += 10
        //   IMem[1]: SUBI R1,R1,1     R1 -= 1
        //   IMem[2]: NOP
        //   IMem[3]: BNEQZ R1,-4      if R1!=0 → jump to IMem[0]
        //   IMem[4]: NOP
        //   IMem[5]: NOP
        //   IMem[6]: HLT
        //
        // After 3 iterations: R2=30, R1=0
        //==========================================================
        $display("\n--- TC_LOOP: Branch predictor learns loop ---");
        begin_test;
        uut.Reg[1] = 3;
        uut.Reg[2] = 0;

        uut.IMem[0] = I_type(ADDI,  5'd2, 5'd2, 16'd10);
        uut.IMem[1] = I_type(SUBI,  5'd1, 5'd1, 16'd1);
        uut.IMem[2] = NOP_INSTR;
        uut.IMem[3] = I_type(BNEQZ, 5'd1, 5'd0, 16'hFFFC); // offset=-4
        uut.IMem[4] = NOP_INSTR;
        uut.IMem[5] = NOP_INSTR;
        uut.IMem[6] = {HLT, 26'd0};
        run_test;
        check(uut.Reg[2], 30, "TC_LOOP R2=30 (3 iterations x 10)");
        check(uut.Reg[1],  0, "TC_LOOP R1=0  (counter exhausted) ");

        //==========================================================
        // TC_FWD: EX/MEM→EX forwarding (back-to-back RAW)
        //   ADD R9,R1,R2   R9=13
        //   SUB R10,R9,R2  R10=10  (R9 forwarded from EX/MEM)
        //==========================================================
        $display("\n--- TC_FWD: EX/MEM->EX forwarding ---");
        begin_test;
        uut.Reg[1] = 10;
        uut.Reg[2] = 3;

        uut.IMem[0] = R_type(ADD, 5'd1, 5'd2, 5'd9);
        uut.IMem[1] = R_type(SUB, 5'd9, 5'd2, 5'd10);
        uut.IMem[2] = {HLT, 26'd0};
        run_test;
        check(uut.Reg[9],  13, "TC_FWD  R9=13  (ADD result)        ");
        check(uut.Reg[10], 10, "TC_FWD  R10=10 (SUB with fwd R9)  ");

        //==========================================================
        // TC_LDUSE: Load-use stall — LW then immediate ADD
        //   LW  R11, 5(R0)    R11 = DMem[5] = 50
        //   ADD R12, R11, R0  R12 = 50  (1 bubble + MEM/WB fwd)
        //==========================================================
        $display("\n--- TC_LDUSE: Load-use stall ---");
        begin_test;
        uut.DMem[5] = 50;

        uut.IMem[0] = I_type(LW,  5'd0, 5'd11, 16'd5);
        uut.IMem[1] = R_type(ADD, 5'd11, 5'd0, 5'd12);
        uut.IMem[2] = {HLT, 26'd0};
        run_test;
        check(uut.Reg[11], 50, "TC_LDUSE R11=50 (loaded value)    ");
        check(uut.Reg[12], 50, "TC_LDUSE R12=50 (ADD after stall) ");

        //==========================================================
        // SUMMARY
        //==========================================================
        $display("\n=============================");
        $display("  PASSED: %0d", pass_count);
        $display("  FAILED: %0d", fail_count);
        $display("=============================\n");
        $finish;
    end

    initial begin #30000; $display("TIMEOUT!"); $finish; end

endmodule