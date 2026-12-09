// 同步环形 FIFO：写口入队 / 读口出队 / 满空与水位 / 帧首尾原子写入
// 帧协议（wr_en=1 的数据拍）：
//   frame_start=1 ：帧首拍，frame_len 给出整帧拍数（>=1），本拍即按整帧空间预判
//   frame_end=1   ：帧尾拍，整帧在此拍一次性提交，读侧此刻才见到全帧
//   首尾同拍     ：单拍帧（frame_len=1）
//   空闲态无帧标记：按无帧散拍旧协议逐拍入队
// 原子保证：
//   一帧从首到尾要么整段落队（提交点 wr_ptr 一次跳到暂存点 tent_ptr+1），
//   要么一拍都不入：帧首空间预判失败即整帧拒收并进入拒收态，吞掉本帧剩余数据拍，
//   frame_drop 在拒收裁决拍拉高、吞拍期保持、帧尾收口拍拉低，与被吞数据拍同命运；
//   提交指针/水位/已入队内容在整个拒收过程中保持帧首之前状态。
module ring_fifo #(
    parameter DEPTH = 8,
    parameter WIDTH = 8,
    parameter ALMOST_FULL = 6,
    parameter ALMOST_EMPTY = 2
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    input  wire             frame_start,
    input  wire             frame_end,
    input  wire [$clog2(DEPTH+1)-1:0] frame_len,
    output wire             frame_busy,
    output reg              frame_ok,
    output reg              frame_drop,
    output wire             full,
    output wire             almost_full,
    input  wire             rd_en,
    output reg  [WIDTH-1:0] rd_data,
    output wire             empty,
    output wire             almost_empty,
    output wire [$clog2(DEPTH+1)-1:0] level
);
    localparam PTR_W = $clog2(DEPTH);
    localparam LVL_W = $clog2(DEPTH+1);
    localparam [PTR_W:0] ONE = {{PTR_W{1'b0}}, 1'b1};

    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [PTR_W:0] wr_ptr;   // 提交写指针：读侧可见边界
    reg [PTR_W:0] rd_ptr;
    reg [PTR_W:0] tent_ptr; // 暂存写指针：帧内投机写入边界，拒收即回滚到 wr_ptr
    reg           in_frame; // 帧进行中（已见帧首，暂存了部分数据）
    reg           dropping; // 拒收态：本帧已判定拒收，吞掉剩余拍直到帧尾
    reg [LVL_W-1:0] remain; // 本帧还剩几拍未处理（含当前拍），帧首载入 frame_len

    // 组合裁决（每拍唯一一套，时序块内只做一次赋值，杜绝多驱动 X）
    reg        nxt_ok;
    reg        nxt_drop;
    reg        nxt_in_frame;
    reg        nxt_dropping;
    reg [PTR_W:0] nxt_wr_ptr;
    reg [PTR_W:0] nxt_tent_ptr;
    reg [LVL_W-1:0] nxt_remain;
    reg          mem_we;    // 本拍是否真写内存（拒收吞拍一律为 0）
    reg [PTR_W-1:0] mem_waddr;

    wire [PTR_W:0] wr_ptr_next = wr_ptr + ONE;
    wire [PTR_W:0] rd_ptr_next = rd_ptr + ONE;

    // 同拍既写又读时水位不变；满态同拍读出后写口仍可入队；空态禁止空读
    wire do_rd = rd_en && !empty;
    // 无帧散拍的旧入队口径（仅空闲态、无帧标记）
    wire do_wr_legacy = wr_en && (!in_frame) && (!dropping) && (!frame_start) && (!full || do_rd);

    // 帧首拍整帧空间预判：本拍读出先腾一格，剩余格数须容下整帧
    wire [LVL_W-1:0] free_after_rd =
        DEPTH[LVL_W-1:0] - (wr_ptr - rd_ptr) + {{(LVL_W-1){1'b0}}, do_rd};
    wire head_fit = (frame_len >= 1) && (free_after_rd >= frame_len);
    // 帧身/帧尾拍暂存区是否还能再落一格
    wire tent_avail =
        (DEPTH[LVL_W-1:0] - (tent_ptr - rd_ptr) + {{(LVL_W-1){1'b0}}, do_rd}) > 0;

    assign level = wr_ptr - rd_ptr;
    assign empty = (level == 0);
    assign full  = (level == DEPTH);
    assign almost_full  = (level >= ALMOST_FULL);
    assign almost_empty = (level <= ALMOST_EMPTY);

    // 帧进行中或拒收吞拍中，波迹上都算「帧未收口」
    assign frame_busy = in_frame || dropping;

    integer i;
    initial begin
        nxt_ok       = 1'b0;
        nxt_drop     = 1'b0;
        nxt_in_frame = 1'b0;
        nxt_dropping = 1'b0;
        nxt_wr_ptr   = 0;
        nxt_tent_ptr = 0;
        nxt_remain   = 0;
        mem_we       = 1'b0;
        mem_waddr    = 0;
    end

    always @(*) begin
        // 默认保持
        nxt_ok       = 1'b0;
        nxt_drop     = frame_drop;
        nxt_in_frame = in_frame;
        nxt_dropping = dropping;
        nxt_wr_ptr   = wr_ptr;
        nxt_tent_ptr = tent_ptr;
        nxt_remain   = remain;
        mem_we       = 1'b0;
        mem_waddr    = wr_ptr[PTR_W-1:0];

        if (!wr_en) begin
            // 无写拍：脉冲类信号拉低，状态保持
            nxt_drop = 1'b0;
        end else if (dropping) begin
            // —— 拒收态：吞掉本帧剩余数据拍，任何一拍都不得入队 ——
            nxt_remain = remain - 1'b1;
            if (frame_end || frame_start || remain == 1) begin
                nxt_dropping = 1'b0;
                nxt_drop = 1'b0;
                // 同拍带帧首标记：按新帧首重新裁决
                if (frame_start) begin
                    if (head_fit) begin
                        nxt_tent_ptr = wr_ptr_next;
                        nxt_remain = frame_len;
                        mem_we = 1'b1;
                        mem_waddr = wr_ptr[PTR_W-1:0];
                        if (frame_end || frame_len == 1) begin
                            nxt_wr_ptr = wr_ptr_next;
                            nxt_ok = 1'b1;
                        end else begin
                            nxt_in_frame = 1'b1;
                        end
                    end else begin
                        nxt_drop = 1'b1;
                        nxt_dropping = !(frame_end || frame_len == 1);
                        nxt_remain = frame_len;
                    end
                end
            end else begin
                // 吞拍中：drop 与被吞数据拍同拍保持
                nxt_drop = 1'b1;
            end
        end else if (!in_frame && frame_start) begin
            // —— 帧首拍：整帧空间预判 ——
            if (head_fit) begin
                nxt_tent_ptr = wr_ptr_next;
                nxt_remain = frame_len - 1'b1;
                mem_we = 1'b1;
                mem_waddr = wr_ptr[PTR_W-1:0];
                if (frame_end || frame_len == 1) begin
                    // 单拍帧：当场整帧提交
                    nxt_wr_ptr = wr_ptr_next;
                    nxt_ok = 1'b1;
                end else begin
                    nxt_in_frame = 1'b1;
                end
                nxt_drop = 1'b0;
            end else begin
                // 帧首预判失败：整帧拒收，进入拒收态吞掉后续拍（不允许丢帧首留后续拍）
                nxt_drop = 1'b1;
                nxt_dropping = !(frame_end || frame_len == 1);
                nxt_remain = frame_len;
            end
        end else if (in_frame) begin
            // —— 帧身 / 帧尾拍：逐拍落暂存，帧尾一次性提交 ——
            nxt_remain = remain - 1'b1;
            if (tent_avail) begin
                nxt_tent_ptr = tent_ptr + ONE;
                mem_we = 1'b1;
                mem_waddr = tent_ptr[PTR_W-1:0];
                if (frame_end || remain == 1) begin
                    // 帧尾落定：整帧一次性提交，读侧此刻才见到全帧
                    nxt_wr_ptr = tent_ptr + ONE;
                    nxt_in_frame = 1'b0;
                    nxt_ok = 1'b1;
                end
            end else begin
                // 预判通过后理论上不会耗尽；仍保留回滚兜底，杜绝半截入队
                nxt_tent_ptr = wr_ptr;
                nxt_in_frame = 1'b0;
                nxt_dropping = !(frame_end || remain == 1);
                nxt_drop = 1'b1;
            end
        end else begin
            // —— 无帧散拍，保持旧协议逐拍入队 ——
            nxt_drop = 1'b0;
            if (do_wr_legacy) begin
                nxt_wr_ptr = wr_ptr_next;
                mem_we = 1'b1;
                mem_waddr = wr_ptr[PTR_W-1:0];
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= 0;
            rd_ptr   <= 0;
            tent_ptr <= 0;
            in_frame <= 1'b0;
            dropping <= 1'b0;
            remain   <= {LVL_W{1'b0}};
            frame_ok   <= 1'b0;
            frame_drop <= 1'b0;
            rd_data <= 0;
            for (i = 0; i < DEPTH; i = i + 1)
                mem[i] <= 0;
        end else begin
            frame_ok   <= nxt_ok;
            frame_drop <= nxt_drop;
            in_frame   <= nxt_in_frame;
            dropping   <= nxt_dropping;
            wr_ptr     <= nxt_wr_ptr;
            tent_ptr   <= nxt_tent_ptr;
            remain     <= nxt_remain;

            if (do_rd) begin
                rd_data <= mem[rd_ptr[PTR_W-1:0]];
                rd_ptr <= rd_ptr_next;
            end

            // 内存写与组合裁决同源：拒收吞拍 mem_we 必为 0，杜绝半截落格
            if (wr_en && mem_we)
                mem[mem_waddr] <= wr_data;
        end
    end
endmodule
