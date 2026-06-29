//=============================================================
// pipe_MIPS32 — 5-stage pipelined MIPS processor
//
// Hazards handled:
//   1. EX/MEM -> EX forwarding       (RAW, ALU back-to-back)
//   2. MEM/WB -> EX forwarding       (RAW, 1 instruction gap)
//   3. Load-use stall + MEM/WB fwd   (RAW, LOAD followed by use)
//   4. Control hazard with:
//        - BHT (64-entry, 2-bit saturating counter)
//        - BTB (64-entry, direct mapped, with valid bit)
//        - Flush on mispredict (direction OR wrong target)
//=============================================================

module pipe_MIPS32 (clk, reset);

input clk;
input reset;

//------------------------------------------------------
// Pipeline registers
//------------------------------------------------------
reg [31:0] PC, IF_ID_IR, IF_ID_NPC;
reg [31:0] ID_EX_IR, ID_EX_NPC, ID_EX_A, ID_EX_B, ID_EX_Imm;
reg [2:0]  ID_EX_type, EX_MEM_type, MEM_WB_type;
reg [31:0] EX_MEM_IR, EX_MEM_ALUOut, EX_MEM_B;
reg        EX_MEM_cond;
reg [31:0] MEM_WB_IR, MEM_WB_ALUOut, MEM_WB_LMD;

//------------------------------------------------------
// Memory and register file
//------------------------------------------------------
reg [31:0] Reg  [0:31];
reg [31:0] IMem [0:1023];
reg [31:0] DMem [0:1023];

//------------------------------------------------------
// Instruction opcodes
//------------------------------------------------------
parameter ADD   = 6'b000000,
          SUB   = 6'b000001,
          AND   = 6'b000010,
          OR    = 6'b000011,
          SLT   = 6'b000100,
          MUL   = 6'b000101,
          HLT   = 6'b111111,
          LW    = 6'b001000,
          SW    = 6'b001001,
          ADDI  = 6'b001010,
          SUBI  = 6'b001011,
          SLTI  = 6'b001100,
          BNEQZ = 6'b001101,
          BEQZ  = 6'b001110;

//------------------------------------------------------
// Pipeline instruction types
//------------------------------------------------------
parameter RR_ALU = 3'b000,
          RM_ALU = 3'b001,
          LOAD   = 3'b010,
          STORE  = 3'b011,
          BRANCH = 3'b100,
          HALT   = 3'b101,
          NOP    = 3'b110;

reg HALTED;

//------------------------------------------------------
// Prediction pipeline registers
// FIX (Bug 2): IF_ID_PredictTarget added so BTB target
// is latched in IF stage (correct cycle) and passed forward
//------------------------------------------------------
reg        IF_ID_PredictTaken;
reg [31:0] IF_ID_PredictPC;
reg [31:0] IF_ID_PredictTarget;   // FIX Bug 2: latch btb_target in IF

reg        ID_EX_PredictTaken;
reg [31:0] ID_EX_PredictPC;
reg [31:0] ID_EX_PredictTarget;   // carries IF_ID_PredictTarget forward

//------------------------------------------------------
// FIX (Bug 3): EX_MEM_flush_kill — marks instructions
// that were fetched on the wrong path during a flush.
// Used to suppress STORE from writing to memory.
//
// TIMING FIX: When flush fires in cycle N:
//   - Branch is in EX  (should NOT be killed)
//   - Wrong-path instr is in ID (squashed by flush → becomes NOP in ID_EX)
//   - Wrong-path instr enters EX in cycle N+1 ← this one needs killing
// So we delay flush by 1 cycle before latching into EX_MEM_flush_kill.
//------------------------------------------------------
reg EX_MEM_flush_kill;
reg flush_delay1;   // 1-cycle delayed flush

//------------------------------------------------------
// BHT module wires
//------------------------------------------------------
wire        predict_taken;
wire [5:0]  bht_pc_index     = PC[5:0];
wire [5:0]  bht_update_index = ID_EX_PredictPC[5:0];

//------------------------------------------------------
// BTB module wires
//------------------------------------------------------
wire [31:0] btb_target;
wire        btb_hit;
wire [5:0]  btb_pc_index     = PC[5:0];
wire [5:0]  btb_update_index = ID_EX_PredictPC[5:0];

//------------------------------------------------------
// MEM/WB forwarding wires
//------------------------------------------------------
wire [4:0] MEM_WB_dest =
    (MEM_WB_type == RR_ALU) ? MEM_WB_IR[15:11] :
    ((MEM_WB_type == RM_ALU) || (MEM_WB_type == LOAD)) ? MEM_WB_IR[20:16] :
    5'd0;

wire MEM_WB_RegWrite =
    (MEM_WB_type == RR_ALU) ||
    (MEM_WB_type == RM_ALU) ||
    (MEM_WB_type == LOAD);

wire [31:0] MEM_WB_Result =
    (MEM_WB_type == LOAD) ? MEM_WB_LMD : MEM_WB_ALUOut;

//------------------------------------------------------
// EX/MEM forwarding wires
//------------------------------------------------------
wire [4:0] EX_MEM_dest =
    (EX_MEM_type == RR_ALU) ? EX_MEM_IR[15:11] :
    ((EX_MEM_type == RM_ALU) || (EX_MEM_type == LOAD)) ? EX_MEM_IR[20:16] :
    5'd0;

wire EX_MEM_RegWrite =
    (EX_MEM_type == RR_ALU) ||
    (EX_MEM_type == RM_ALU) ||
    (EX_MEM_type == LOAD);

wire [4:0] ID_EX_rs = ID_EX_IR[25:21];
wire [4:0] ID_EX_rt = ID_EX_IR[20:16];

//------------------------------------------------------
// Forwarding unit — combinational
// if/else if/else ensures EX/MEM has priority over MEM/WB
//------------------------------------------------------
reg [31:0] ForwardA;
reg [31:0] ForwardB;

always @(*) begin
    if (EX_MEM_RegWrite && (EX_MEM_dest != 0) && (EX_MEM_dest == ID_EX_rs))
        ForwardA = EX_MEM_ALUOut;
    else if (MEM_WB_RegWrite && (MEM_WB_dest != 0) && (MEM_WB_dest == ID_EX_rs))
        ForwardA = MEM_WB_Result;
    else
        ForwardA = ID_EX_A;

    if (EX_MEM_RegWrite && (EX_MEM_dest != 0) && (EX_MEM_dest == ID_EX_rt))
        ForwardB = EX_MEM_ALUOut;
    else if (MEM_WB_RegWrite && (MEM_WB_dest != 0) && (MEM_WB_dest == ID_EX_rt))
        ForwardB = MEM_WB_Result;
    else
        ForwardB = ID_EX_B;
end

//------------------------------------------------------
// actual_taken uses ForwardA (forwarded value)
//------------------------------------------------------
wire actual_taken =
    ((ID_EX_IR[31:26] == BEQZ)  && (ForwardA == 0)) ||
    ((ID_EX_IR[31:26] == BNEQZ) && (ForwardA != 0));

//------------------------------------------------------
// Instantiate BHT
//------------------------------------------------------
bht bht_module (
    .clk          (clk),
    .reset        (reset),
    .pc_index     (bht_pc_index),
    .predict_taken(predict_taken),
    .update_index (bht_update_index),
    .update_en    (ID_EX_type == BRANCH),
    .actual_taken (actual_taken)
);

//------------------------------------------------------
// Instantiate BTB
//------------------------------------------------------
btb btb_module (
    .clk                (clk),
    .reset              (reset),
    .pc_index           (btb_pc_index),
    .branch_address_out (btb_target),
    .btb_hit            (btb_hit),
    .update_btb         (ID_EX_type == BRANCH && actual_taken),
    .update_index       (btb_update_index),
    .branch_address_in  (ID_EX_NPC + ID_EX_Imm)
);

//------------------------------------------------------
// Load-use hazard detection
// Only stall when the dependent instruction actually reads
// the register being loaded
//------------------------------------------------------
wire [4:0] IF_ID_rs = IF_ID_IR[25:21];
wire [4:0] IF_ID_rt = IF_ID_IR[20:16];
wire [5:0] IF_ID_op = IF_ID_IR[31:26];

wire IF_ID_reads_rs =
    (IF_ID_op == ADD  || IF_ID_op == SUB  || IF_ID_op == AND  ||
     IF_ID_op == OR   || IF_ID_op == SLT  || IF_ID_op == MUL  ||
     IF_ID_op == ADDI || IF_ID_op == SUBI || IF_ID_op == SLTI ||
     IF_ID_op == LW   || IF_ID_op == SW   ||
     IF_ID_op == BEQZ || IF_ID_op == BNEQZ);

wire IF_ID_reads_rt =
    (IF_ID_op == ADD  || IF_ID_op == SUB  || IF_ID_op == AND  ||
     IF_ID_op == OR   || IF_ID_op == SLT  || IF_ID_op == MUL  ||
     IF_ID_op == SW);

wire Load_Hazard =
    (ID_EX_type == LOAD) &&
    (
        (IF_ID_reads_rs && (ID_EX_IR[20:16] == IF_ID_rs) && (IF_ID_rs != 5'd0)) ||
        (IF_ID_reads_rt && (ID_EX_IR[20:16] == IF_ID_rt) && (IF_ID_rt != 5'd0))
    );

wire PC_Write      = ~Load_Hazard;
wire IF_ID_Write   = ~Load_Hazard;
wire Insert_Bubble =  Load_Hazard;

//------------------------------------------------------
// Mispredict detection
// Covers both wrong direction AND wrong target
//------------------------------------------------------
wire [31:0] actual_target = ID_EX_NPC + ID_EX_Imm;

wire mispredicted =
    (ID_EX_type == BRANCH) &&
    (
        (actual_taken != ID_EX_PredictTaken) ||
        (actual_taken && ID_EX_PredictTaken && (actual_target != ID_EX_PredictTarget))
    );

wire flush = mispredicted;

wire [31:0] correct_PC =
    actual_taken ? actual_target : ID_EX_NPC;

//---------------------------------------------------------
// IF STAGE
//---------------------------------------------------------
always @(posedge clk)
begin
    if (reset) begin
        PC                  <= 32'd0;
        IF_ID_IR            <= 32'd0;
        IF_ID_NPC           <= 32'd0;
        IF_ID_PredictTaken  <= 1'b0;
        IF_ID_PredictPC     <= 32'd0;
        IF_ID_PredictTarget <= 32'd0;   // FIX Bug 2
        flush_delay1        <= 1'b0;
        HALTED              <= 1'b0;
    end
    else if (HALTED == 0)
    begin
        if (flush)
        begin
            // Redirect to correct PC, squash wrong fetch
            PC                  <= #2 correct_PC;
            IF_ID_IR            <= #2 32'd0;
            IF_ID_NPC           <= #2 32'd0;
            IF_ID_PredictTaken  <= #2 1'b0;
            IF_ID_PredictPC     <= #2 32'd0;
            IF_ID_PredictTarget <= #2 32'd0;   // FIX Bug 2
        end
        else if (PC_Write)
        begin
            IF_ID_IR            <= #2 IMem[PC];
            IF_ID_NPC           <= #2 PC + 1;
            IF_ID_PredictTaken  <= #2 predict_taken;
            IF_ID_PredictPC     <= #2 PC;
            // FIX Bug 2: latch btb_target HERE in IF stage
            // (btb_target is indexed by current PC — correct cycle)
            IF_ID_PredictTarget <= #2 btb_target;

            // Jump to BTB target only if BHT says taken AND BTB is valid
            if (predict_taken && btb_hit)
                PC <= #2 btb_target;
            else
                PC <= #2 PC + 1;
        end
        // When Load_Hazard: PC_Write=0 → PC and IF_ID freeze
        // Always advance the flush delay pipeline
        flush_delay1 <= #2 flush;
    end
end

//---------------------------------------------------------
// ID STAGE
//---------------------------------------------------------
always @(posedge clk)
begin
    if (reset) begin
        ID_EX_type          <= NOP;
        ID_EX_IR            <= 32'd0;
        ID_EX_A             <= 32'd0;
        ID_EX_B             <= 32'd0;
        ID_EX_Imm           <= 32'd0;
        ID_EX_NPC           <= 32'd0;
        ID_EX_PredictTaken  <= 1'b0;
        ID_EX_PredictPC     <= 32'd0;
        ID_EX_PredictTarget <= 32'd0;
    end
    else if (HALTED == 0)
    begin
        if (flush)
        begin
            // Squash wrong instruction in ID
            ID_EX_IR            <= #2 32'd0;
            ID_EX_A             <= #2 32'd0;
            ID_EX_B             <= #2 32'd0;
            ID_EX_Imm           <= #2 32'd0;
            ID_EX_NPC           <= #2 32'd0;
            ID_EX_type          <= #2 NOP;
            ID_EX_PredictTaken  <= #2 1'b0;
            ID_EX_PredictPC     <= #2 32'd0;
            ID_EX_PredictTarget <= #2 32'd0;
        end
        else if (Insert_Bubble)
        begin
            // Load-use stall bubble
            ID_EX_IR            <= #2 32'd0;
            ID_EX_A             <= #2 32'd0;
            ID_EX_B             <= #2 32'd0;
            ID_EX_Imm           <= #2 32'd0;
            ID_EX_NPC           <= #2 32'd0;
            ID_EX_type          <= #2 NOP;
            ID_EX_PredictTaken  <= #2 1'b0;
            ID_EX_PredictPC     <= #2 32'd0;
            ID_EX_PredictTarget <= #2 32'd0;
        end
        else
        begin
            // WB -> ID bypass
            if (IF_ID_IR[25:21] == 0)
                ID_EX_A <= #2 32'd0;
            else if (MEM_WB_RegWrite && (MEM_WB_dest == IF_ID_IR[25:21]))
                ID_EX_A <= #2 MEM_WB_Result;
            else
                ID_EX_A <= #2 Reg[IF_ID_IR[25:21]];

            if (IF_ID_IR[20:16] == 0)
                ID_EX_B <= #2 32'd0;
            else if (MEM_WB_RegWrite && (MEM_WB_dest == IF_ID_IR[20:16]))
                ID_EX_B <= #2 MEM_WB_Result;
            else
                ID_EX_B <= #2 Reg[IF_ID_IR[20:16]];

            ID_EX_NPC           <= #2 IF_ID_NPC;
            ID_EX_IR            <= #2 IF_ID_IR;
            ID_EX_Imm           <= #2 {{16{IF_ID_IR[15]}}, IF_ID_IR[15:0]};
            ID_EX_PredictTaken  <= #2 IF_ID_PredictTaken;
            ID_EX_PredictPC     <= #2 IF_ID_PredictPC;
            // FIX Bug 2: pass the correctly latched target forward
            ID_EX_PredictTarget <= #2 IF_ID_PredictTarget;

            case (IF_ID_IR[31:26])
                ADD, SUB, AND, OR, SLT, MUL: ID_EX_type <= #2 RR_ALU;
                ADDI, SUBI, SLTI:            ID_EX_type <= #2 RM_ALU;
                LW:                          ID_EX_type <= #2 LOAD;
                SW:                          ID_EX_type <= #2 STORE;
                BNEQZ, BEQZ:                 ID_EX_type <= #2 BRANCH;
                HLT:                         ID_EX_type <= #2 HALT;
                default:                     ID_EX_type <= #2 NOP;
            endcase
        end
    end
end

//---------------------------------------------------------
// EX STAGE
//---------------------------------------------------------
always @(posedge clk)
begin
    if (reset) begin
        EX_MEM_type      <= NOP;
        EX_MEM_IR        <= 32'd0;
        EX_MEM_ALUOut    <= 32'd0;
        EX_MEM_B         <= 32'd0;
        EX_MEM_cond      <= 1'b0;
        EX_MEM_flush_kill <= 1'b0;   // FIX Bug 3
    end
    else if (HALTED == 0)
    begin
        EX_MEM_type      <= #2 ID_EX_type;
        EX_MEM_IR        <= #2 ID_EX_IR;
        // TIMING FIX: use flush_delay1 (flush delayed by 1 cycle).
        // In cycle N flush fires → branch is in EX (correct, don't kill).
        // In cycle N+1 flush_delay1 is high → wrong-path instr now in EX → kill it.
        EX_MEM_flush_kill <= #2 flush_delay1;

        case (ID_EX_type)
            RR_ALU:
            begin
                case (ID_EX_IR[31:26])
                    ADD:     EX_MEM_ALUOut <= #2 ForwardA + ForwardB;
                    SUB:     EX_MEM_ALUOut <= #2 ForwardA - ForwardB;
                    AND:     EX_MEM_ALUOut <= #2 ForwardA & ForwardB;
                    OR:      EX_MEM_ALUOut <= #2 ForwardA | ForwardB;
                    SLT:     EX_MEM_ALUOut <= #2 ForwardA < ForwardB;
                    MUL:     EX_MEM_ALUOut <= #2 ForwardA * ForwardB;
                    default: EX_MEM_ALUOut <= #2 32'hxxxxxxxx;
                endcase
            end
            RM_ALU:
            begin
                case (ID_EX_IR[31:26])
                    ADDI:    EX_MEM_ALUOut <= #2 ForwardA + ID_EX_Imm;
                    SUBI:    EX_MEM_ALUOut <= #2 ForwardA - ID_EX_Imm;
                    SLTI:    EX_MEM_ALUOut <= #2 ForwardA < ID_EX_Imm;
                    default: EX_MEM_ALUOut <= #2 32'hxxxxxxxx;
                endcase
            end
            LOAD, STORE:
            begin
                EX_MEM_ALUOut <= #2 ForwardA + ID_EX_Imm;
                EX_MEM_B      <= #2 ForwardB;
            end
            BRANCH:
            begin
                EX_MEM_ALUOut <= #2 ID_EX_NPC + ID_EX_Imm;
                EX_MEM_cond   <= #2 (ForwardA == 0);
            end
            NOP: ;
        endcase
    end
end

//---------------------------------------------------------
// MEM STAGE
//---------------------------------------------------------
always @(posedge clk)
begin
    if (reset) begin
        MEM_WB_type   <= NOP;
        MEM_WB_IR     <= 32'd0;
        MEM_WB_ALUOut <= 32'd0;
        MEM_WB_LMD    <= 32'd0;
    end
    else if (HALTED == 0)
    begin
        MEM_WB_type <= #2 EX_MEM_type;
        MEM_WB_IR   <= #2 EX_MEM_IR;

        case (EX_MEM_type)
            RR_ALU, RM_ALU:
                MEM_WB_ALUOut <= #2 EX_MEM_ALUOut;
            LOAD:
                MEM_WB_LMD <= #2 DMem[EX_MEM_ALUOut];
            STORE:
                // FIX Bug 3: suppress STORE if it was on the wrong path
                if (!EX_MEM_flush_kill)
                    DMem[EX_MEM_ALUOut] <= #2 EX_MEM_B;
        endcase
    end
end

//---------------------------------------------------------
// WB STAGE
//---------------------------------------------------------
always @(posedge clk)
begin
    if (reset) begin
        // HALTED cleared in IF stage reset block
    end
    else if (HALTED == 0)
    begin
        case (MEM_WB_type)
            RR_ALU: Reg[MEM_WB_IR[15:11]] <= #2 MEM_WB_ALUOut;
            RM_ALU: Reg[MEM_WB_IR[20:16]] <= #2 MEM_WB_ALUOut;
            LOAD:   Reg[MEM_WB_IR[20:16]] <= #2 MEM_WB_LMD;
            HALT:   HALTED <= #2 1'b1;
        endcase
    end
end

endmodule
