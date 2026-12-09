`timescale 1ns/1ps

// 环队测试台：
//   阶段一 旧口径回归（空读/满写/水位/同拍读写/复位/三档深度）
//   阶段二 R08 帧原子：剩余两格来三拍帧（拒收红态）、恰好等长帧（整进绿态）、
//                     跨几乎满线长帧、帧缝邻激励、单拍帧
//   阶段三 R16 中环抽测：拒收不污染、复位中断帧、半截结论不被冲掉
//   阶段四 R32 深环长帧：跨几乎满线长帧、恰满整进、满态拒收再读后整进、整包序核对
// ROW   ：每拍波迹行，帧标记列与数据拍同拍可见
// FRAME ：每帧结论行（整进/拒收、长度、起止拍、拒收前后水位）
// SNAP  ：命名水位快照，供导出红/绿两态锚点
module tb_ring_fifo;
    reg clk = 0;
    reg rst_n = 0;
    reg [1:0] depth_sel = 0;
    reg wr_en = 0;
    reg [7:0] wr_data = 0;
    reg frame_start = 0;
    reg frame_end = 0;
    reg [5:0] frame_len = 0;
    reg rd_en = 0;
    wire full, almost_full, empty, almost_empty;
    wire frame_busy, frame_ok, frame_drop;
    wire [7:0] rd_data;
    wire [5:0] level;

    always #5 clk = ~clk;

    ring_fifo_top dut (
        .clk(clk), .rst_n(rst_n), .depth_sel(depth_sel),
        .wr_en(wr_en), .wr_data(wr_data),
        .frame_start(frame_start), .frame_end(frame_end), .frame_len(frame_len),
        .frame_busy(frame_busy), .frame_ok(frame_ok), .frame_drop(frame_drop),
        .full(full), .almost_full(almost_full),
        .rd_en(rd_en), .rd_data(rd_data), .empty(empty), .almost_empty(almost_empty),
        .level(level)
    );

    integer cycle;
    integer fail;
    integer i;
    integer seen_level;
    integer lvl_before, lvl_after;
    integer start_cycle, end_cycle;
    reg [7:0] frame_buf [0:31];

    task tick;
        begin
            @(posedge clk);
            #1;
            cycle = cycle + 1;
            $display("ROW %0d sel=%0d wr=%0d wd=%02h fs=%0d fe=%0d fl=%0d rd=%0d rdv=%02h full=%0d empty=%0d af=%0d ae=%0d busy=%0d ok=%0d drop=%0d lvl=%0d",
                cycle, depth_sel, wr_en, wr_data, frame_start, frame_end, frame_len,
                rd_en, rd_data, full, empty, almost_full, almost_empty,
                frame_busy, frame_ok, frame_drop, level);
        end
    endtask

    task check(input integer cond, input [255:0] msg);
        begin
            if (!cond) begin
                $display("FAIL %0s @%0d", msg, cycle);
                fail = fail + 1;
            end
        end
    endtask

    task expect_level(input integer exp);
        begin
            if (level !== exp) begin
                $display("FAIL level got=%0d exp=%0d @%0d", level, exp, cycle);
                fail = fail + 1;
            end
        end
    endtask

    task snap(input [511:0] name);
        begin
            $display("SNAP 节拍=%0d sel=%0d 名=%0s 水位=%0d 满=%0d 空=%0d 几乎满=%0d",
                cycle, depth_sel, name, level, full, empty, almost_full);
        end
    endtask

    // 无帧散写入队
    task wr_legacy(input [7:0] d);
        begin
            wr_en = 1; wr_data = d; frame_start = 0; frame_end = 0; frame_len = 0;
            tick;
            wr_en = 0;
        end
    endtask

    // 读一拍并核数据：rd_data 在 posedge 后更新，#1 时即本拍读出值，须在拉低 rd_en 前核对
    task rd_expect(input [7:0] exp);
        begin
            rd_en = 1; tick;
            if (rd_data !== exp) begin
                $display("FAIL rd_data got=%02h exp=%02h @%0d", rd_data, exp, cycle);
                fail = fail + 1;
            end
            rd_en = 0;
        end
    endtask

    // 发一帧并核对原子结论
    // expect_accept=1 期望整进，0 期望拒收
    task send_frame(input integer len, input integer expect_accept);
        integer k;
        integer committed_during;
        begin
            lvl_before = level;
            start_cycle = cycle + 1;
            committed_during = lvl_before;
            for (k = 0; k < len; k = k + 1) begin
                wr_en = 1;
                wr_data = frame_buf[k];
                frame_start = (k == 0) ? 1'b1 : 1'b0;
                frame_end   = (k == len - 1) ? 1'b1 : 1'b0;
                frame_len   = (k == 0) ? len[5:0] : 6'd0;
                tick;
                // 帧未收口前：提交水位不得动、不得发 ok、忙标记须亮（多拍帧）
                if (k < len - 1) begin
                    check(frame_ok === 1'b0, "frame_ok before tail");
                    check(level === committed_during, "committed level moved mid-frame");
                    if (len > 1)
                        check(frame_busy === 1'b1, "busy low mid-frame");
                end
                // 帧首拍帧标记须与数据拍同拍出现
                if (k == 0)
                    check(frame_start === 1'b1, "frame_start marker missing");
                if (k == len - 1)
                    check(frame_end === 1'b1, "frame_end marker missing");
                // 拒收帧：裁决拍（帧首）必见 drop，多拍帧吞拍期保持、帧尾收口拍拉低；
                // 单拍帧唯一一拍即裁决即收口，drop 在该拍保持高、下一拍拉低
                if (!expect_accept && k == 0)
                    check(frame_drop === 1'b1, "reject: drop missing at decision beat");
                if (!expect_accept && len > 1 && k > 0 && k < len - 1)
                    check(frame_drop === 1'b1, "reject: drop not held while draining");
                if (!expect_accept && len > 1 && k == len - 1)
                    check(frame_drop === 1'b0, "reject: drop must clear at tail beat");
            end
            wr_en = 0; frame_start = 0; frame_end = 0; frame_len = 0;
            end_cycle = cycle;
            lvl_after = level;
            if (expect_accept) begin
                check(frame_ok === 1'b1, "accept: frame_ok missing");
                check(frame_drop === 1'b0, "accept: unexpected drop");
                check(frame_busy === 1'b0, "accept: busy stuck");
                check(level === lvl_before + len, "accept: level delta != frame len");
                $display("FRAME sel=%0d 结果=ACCEPT 长度=%0d 起拍=%0d 止拍=%0d 水位前=%0d 水位后=%0d",
                    depth_sel, len, start_cycle, end_cycle, lvl_before, lvl_after);
            end else begin
                check(frame_ok === 1'b0, "reject: unexpected ok");
                check(frame_busy === 1'b0, "reject: busy stuck");
                check(level === lvl_before, "reject: level changed");
                // 多拍帧帧尾收口拍 drop 已拉低；单拍帧 drop 在其唯一数据拍保持后，下一无数据拍拉低
                if (len > 1)
                    check(frame_drop === 1'b0, "reject: drop must be clear after frame");
                else
                    check(frame_drop === 1'b1, "single-beat reject: drop must mark the beat");
                $display("FRAME sel=%0d 结果=REJECT 长度=%0d 起拍=%0d 止拍=%0d 水位前=%0d 水位后=%0d",
                    depth_sel, len, start_cycle, end_cycle, lvl_before, lvl_after);
            end
        end
    endtask

    initial begin
        cycle = 0;
        fail = 0;
        $display("BEGIN ringfifo tb");
        rst_n = 0;
        wr_en = 0; rd_en = 0; wr_data = 0; depth_sel = 0;
        frame_start = 0; frame_end = 0;
        repeat (3) tick;
        rst_n = 1;
        tick;

        // ============ 阶段一：旧口径回归（R08） ============
        // 空读不得下水
        rd_en = 1; tick; rd_en = 0; expect_level(0);
        if (!empty) begin $display("FAIL empty"); fail = fail + 1; end

        // 入队 5 笔
        for (i = 0; i < 5; i = i + 1)
            wr_legacy(8'h10 + i);
        tick; expect_level(5);

        // 出队 2 笔
        rd_expect(8'h10);
        rd_expect(8'h11);
        tick; expect_level(3);

        // 填到满
        for (i = 0; i < 5; i = i + 1)
            wr_legacy(8'hA0 + i);
        tick; expect_level(8);
        if (!full) begin $display("FAIL full"); fail = fail + 1; end
        if (!almost_full) begin $display("FAIL almost_full"); fail = fail + 1; end

        // 满写不得涨水位
        seen_level = level;
        wr_en = 1; wr_data = 8'hFF; frame_start = 0; frame_end = 0; tick; wr_en = 0; tick;
        if (level !== seen_level) begin $display("FAIL full-write"); fail = fail + 1; end

        // 同拍读写（满态）：读出腾位后写口可入，水位仍满
        wr_en = 1; wr_data = 8'h55; rd_en = 1; tick;
        wr_en = 0; rd_en = 0; tick;
        expect_level(8);
        if (!full) begin $display("FAIL full after concurrent"); fail = fail + 1; end

        // 复位清零
        rst_n = 0; tick; rst_n = 1; tick; expect_level(0);
        check(frame_busy === 1'b0, "busy not cleared by reset");

        // R16 旧口径
        depth_sel = 2'd1;
        for (i = 0; i < 10; i = i + 1)
            wr_legacy(i[7:0]);
        tick; expect_level(10);
        if (almost_empty) begin $display("FAIL almost_empty should be low"); fail = fail + 1; end

        for (i = 0; i < 4; i = i + 1) begin
            wr_legacy(8'h30 + i); tick;
            rd_en = 1; tick; rd_en = 0; tick;
        end
        expect_level(10);

        for (i = 0; i < 7; i = i + 1) begin
            rd_en = 1; tick;
        end
        rd_en = 0; tick; expect_level(3);
        if (!almost_empty) begin $display("FAIL almost_empty"); fail = fail + 1; end

        // R32 旧口径
        rst_n = 0; tick; rst_n = 1; tick;
        depth_sel = 2'd2;
        for (i = 0; i < 20; i = i + 1)
            wr_legacy(8'h40 + i);
        tick; expect_level(20);

        for (i = 0; i < 8; i = i + 1) begin
            rd_en = 1; tick;
        end
        rd_en = 0; tick; expect_level(12);

        // ============ 阶段二：R08 帧原子 ============
        rst_n = 0; tick; rst_n = 1; tick;
        depth_sel = 2'd0;
        expect_level(0);

        // F1 剩余两格来三拍帧：拒收红态，水位与内容不动
        for (i = 0; i < 6; i = i + 1)
            wr_legacy(8'h20 + i);
        tick; expect_level(6);
        snap("R08_RED_BEFORE");
        frame_buf[0] = 8'hF1; frame_buf[1] = 8'hF2; frame_buf[2] = 8'hF3;
        send_frame(3, 0);
        snap("R08_RED_AFTER");
        // 同水位可稳定复现拒收
        send_frame(3, 0);
        // 已入队内容须原样：六笔散拍依次可出，帧数据一字不漏
        for (i = 0; i < 6; i = i + 1)
            rd_expect(8'h20 + i);
        tick; expect_level(0);

        // 读腾一格后同长度帧可整进（红转绿，同轮可对）
        for (i = 0; i < 5; i = i + 1)
            wr_legacy(8'h30 + i);
        tick; expect_level(5);
        frame_buf[0] = 8'hE1; frame_buf[1] = 8'hE2; frame_buf[2] = 8'hE3;
        send_frame(3, 1);
        expect_level(8);
        // 整包序：散拍在前、整帧连续在后
        for (i = 0; i < 5; i = i + 1)
            rd_expect(8'h30 + i);
        rd_expect(8'hE1); rd_expect(8'hE2); rd_expect(8'hE3);
        tick; expect_level(0);

        // F2 恰好等长帧：剩三格来三拍帧，整进绿态锚点
        for (i = 0; i < 5; i = i + 1)
            wr_legacy(8'h40 + i);
        tick; expect_level(5);
        frame_buf[0] = 8'h51; frame_buf[1] = 8'h52; frame_buf[2] = 8'h53;
        send_frame(3, 1);
        expect_level(8);
        snap("R08_GREEN");
        for (i = 0; i < 5; i = i + 1)
            rd_expect(8'h40 + i);
        rd_expect(8'h51); rd_expect(8'h52); rd_expect(8'h53);
        tick; expect_level(0);

        // F2b 单拍帧：剩一格恰整进；满态单拍帧拒收且不留拒收态
        for (i = 0; i < 7; i = i + 1)
            wr_legacy(8'h60 + i);
        tick; expect_level(7);
        frame_buf[0] = 8'h6F;
        send_frame(1, 1);
        expect_level(8);
        frame_buf[0] = 8'h7F;
        send_frame(1, 0);
        expect_level(8);
        check(frame_busy === 1'b0, "busy stuck after single-beat reject");
        // 读腾一格后散拍立即可入，证明拒收态未吞后续
        rd_en = 1; tick; rd_en = 0; expect_level(7);
        wr_legacy(8'h7E);
        expect_level(8);
        for (i = 0; i < 8; i = i + 1) begin
            rd_en = 1; tick;
        end
        rd_en = 0; tick; expect_level(0);

        // F2c 拒收态同拍直接起新帧（无空闲间隔）：旧帧尾与新帧首共拍，新帧须整进且首格不丢
        for (i = 0; i < 6; i = i + 1)
            wr_legacy(8'hD0 + i);
        tick; expect_level(6);
        // 旧三拍帧预判失败：帧首拒收，进入吞拍
        wr_en = 1; wr_data = 8'hE1; frame_start = 1; frame_end = 0; frame_len = 3; tick;
        check(frame_drop === 1'b1 && frame_busy === 1'b1, "old frame head reject");
        check(level === 6, "reject head moved level");
        // 第二拍仅吞旧帧身
        wr_en = 1; wr_data = 8'hE2; frame_start = 0; frame_end = 0; frame_len = 0; tick;
        check(frame_drop === 1'b1 && level === 6, "drain beat held drop");
        // 旧帧尾（虚拟）与新帧首共拍：frame_end 属于新帧，新帧长 2 故本拍 fe=0；
        // 旧帧吞拍由内部 remain 收口，本拍数据即新帧首拍落暂存
        wr_en = 1; wr_data = 8'h9A; frame_start = 1; frame_end = 0; frame_len = 2; tick;
        check(frame_busy === 1'b1 && frame_ok === 1'b0 && level === 6, "new head staged, not committed");
        // 新帧尾：整帧提交，水位 6→8
        wr_en = 1; wr_data = 8'h9B; frame_start = 0; frame_end = 1; frame_len = 0; tick;
        wr_en = 0; frame_end = 0;
        check(frame_ok === 1'b1 && frame_drop === 1'b0, "back-to-back frame accepted");
        expect_level(8);
        // 整包序：六散拍 + 新帧两连；拒收帧 E 一字不入，且新帧首格 9A 不丢
        for (i = 0; i < 6; i = i + 1)
            rd_expect(8'hD0 + i);
        rd_expect(8'h9A); rd_expect(8'h9B);
        tick; expect_level(0);

        // F3 跨几乎满线长帧：帧中途几乎满不得亮，尾拍提交一次到位
        for (i = 0; i < 5; i = i + 1)
            wr_legacy(8'h80 + i);
        tick; expect_level(5);
        check(almost_full === 1'b0, "almost_full asserted at level 5");
        frame_buf[0] = 8'hB1; frame_buf[1] = 8'hB2; frame_buf[2] = 8'hB3;
        lvl_before = level;
        // 帧首
        wr_en = 1; wr_data = frame_buf[0]; frame_start = 1; frame_end = 0; frame_len = 3; tick;
        check(level === 5, "level moved on frame head");
        check(almost_full === 1'b0, "almost_full lit during frame staging");
        check(frame_busy === 1'b1, "busy low on frame head");
        // 帧身
        wr_en = 1; wr_data = frame_buf[1]; frame_start = 0; frame_end = 0; frame_len = 0; tick;
        check(level === 5, "level moved on frame body");
        check(almost_full === 1'b0, "almost_full lit on frame body");
        // 帧尾
        wr_en = 1; wr_data = frame_buf[2]; frame_start = 0; frame_end = 1; frame_len = 0; tick;
        wr_en = 0; frame_start = 0; frame_end = 0; frame_len = 0;
        check(frame_ok === 1'b1, "frame_ok missing at frame tail");
        check(level === 8, "tail commit did not reach full");
        check(full === 1'b1 && almost_full === 1'b1, "full/almost_full not both lit");
        $display("FRAME sel=%0d 结果=%0s 长度=%0d 起拍=%0d 止拍=%0d 水位前=%0d 水位后=%0d",
            depth_sel, "ACCEPT", 3, start_cycle, cycle, lvl_before, level);
        for (i = 0; i < 5; i = i + 1)
            rd_expect(8'h80 + i);
        rd_expect(8'hB1); rd_expect(8'hB2); rd_expect(8'hB3);
        tick; expect_level(0);

        // F4 帧缝邻激励：帧开时读侧只见旧边界，邻写不得插进半截帧缝
        wr_legacy(8'h70); wr_legacy(8'h71); wr_legacy(8'h72);
        tick; expect_level(3);
        // 帧首
        wr_en = 1; wr_data = 8'hA1; frame_start = 1; frame_end = 0; frame_len = 3; tick;
        check(level === 3, "level moved at seam head");
        // 帧身同拍读：只能读到已提交的旧数据；同拍读出使提交水位由三落二
        wr_en = 1; wr_data = 8'hA2; frame_start = 0; frame_end = 0; frame_len = 0; rd_en = 1; tick;
        rd_en = 0;
        if (rd_data !== 8'h70) begin $display("FAIL seam read got=%02h exp=70", rd_data); fail = fail + 1; end
        check(level === 2, "level moved during seam read");
        // 帧尾同拍读：提交当拍读到次旧数据，整帧仍连续
        wr_en = 1; wr_data = 8'hA3; frame_start = 0; frame_end = 1; frame_len = 0; rd_en = 1; tick;
        wr_en = 0; frame_end = 0; frame_len = 0; rd_en = 0;
        if (rd_data !== 8'h71) begin $display("FAIL seam read got=%02h exp=71", rd_data); fail = fail + 1; end
        check(frame_ok === 1'b1, "seam frame not accepted");
        expect_level(4);
        // 邻激励五写：满写抑制下能入几入几，全部落在整帧之后
        for (i = 0; i < 5; i = i + 1)
            wr_legacy(8'hC0 + i);
        // 整包序核对：旧尾 + 连续整帧 + 邻写
        rd_expect(8'h72);
        rd_expect(8'hA1); rd_expect(8'hA2); rd_expect(8'hA3);
        rd_expect(8'hC0); rd_expect(8'hC1); rd_expect(8'hC2); rd_expect(8'hC3);
        expect_level(0);
        snap("R08_SEAM");

        // ============ 阶段三：R16 中环抽测 ============
        rst_n = 0; tick; rst_n = 1; tick;
        depth_sel = 2'd1;
        for (i = 0; i < 13; i = i + 1)
            wr_legacy(8'h10 + i);
        tick; expect_level(13);
        snap("R16_FILL_STAGE");
        // 剩三格来三拍帧：先整进恰满
        frame_buf[0] = 8'hD1; frame_buf[1] = 8'hD2; frame_buf[2] = 8'hD3;
        send_frame(3, 1);
        expect_level(16);
        check(full === 1'b1, "mid frame accept did not fill");
        // 满态再来三拍帧：帧首即拒收，后两拍被吞，水位不变；前后快照同帧同水位
        snap("R16_RED_BEFORE");
        frame_buf[0] = 8'hE1; frame_buf[1] = 8'hE2; frame_buf[2] = 8'hE3;
        send_frame(3, 0);
        snap("R16_RED_AFTER");
        expect_level(16);
        check(frame_busy === 1'b0, "busy stuck after reject drain");
        // 整包序：十三散拍 + 整帧三连，拒收帧一字不入
        for (i = 0; i < 13; i = i + 1)
            rd_expect(8'h10 + i);
        rd_expect(8'hD1); rd_expect(8'hD2); rd_expect(8'hD3);
        tick; expect_level(0);

        // 复位可中断开了一半的帧：声明四拍、只发两拍即复位，帧不得在复位前收口
        wr_legacy(8'h90);
        wr_en = 1; wr_data = 8'h91; frame_start = 1; frame_end = 0; frame_len = 4; tick;
        wr_en = 1; wr_data = 8'h92; frame_start = 0; frame_end = 0; frame_len = 0; tick;
        check(frame_busy === 1'b1, "busy low in mid half-frame");
        check(frame_ok === 1'b0, "half frame committed before reset");
        wr_en = 0; wr_data = 0; frame_start = 0; frame_end = 0; frame_len = 0;
        rst_n = 0; tick; rst_n = 1; tick;
        expect_level(0);
        check(frame_busy === 1'b0, "busy stuck after half-frame reset");
        check(frame_ok === 1'b0 && frame_drop === 1'b0, "reset left frame pulse");

        // 中环再抽一次整进，确认半截帧结论未被冲掉
        for (i = 0; i < 12; i = i + 1)
            wr_legacy(8'hB0 + i);
        tick; expect_level(12);
        frame_buf[0] = 8'hF1; frame_buf[1] = 8'hF2; frame_buf[2] = 8'hF3; frame_buf[3] = 8'hF4;
        send_frame(4, 1);
        expect_level(16);
        for (i = 0; i < 12; i = i + 1)
            rd_expect(8'hB0 + i);
        rd_expect(8'hF1); rd_expect(8'hF2); rd_expect(8'hF3); rd_expect(8'hF4);
        tick; expect_level(0);

        // ============ 阶段四：R32 深环长帧 ============
        rst_n = 0; tick; rst_n = 1; tick;
        depth_sel = 2'd2;
        for (i = 0; i < 12; i = i + 1)
            wr_legacy(8'h20 + i);
        tick; expect_level(12);
        // 十二拍长帧跨几乎满线（24）：提交前几乎满不亮，尾拍到线
        for (i = 0; i < 12; i = i + 1)
            frame_buf[i] = 8'hA0 + i;
        lvl_before = level;
        wr_en = 1; wr_data = frame_buf[0]; frame_start = 1; frame_end = 0; frame_len = 12; tick;
        check(almost_full === 1'b0, "almost_full lit at long head");
        for (i = 1; i < 11; i = i + 1) begin
            wr_en = 1; wr_data = frame_buf[i]; frame_start = 0; frame_end = 0; frame_len = 0; tick;
            check(level === 12, "long frame committed early");
            check(almost_full === 1'b0, "almost_full lit mid long frame");
        end
        wr_en = 1; wr_data = frame_buf[11]; frame_start = 0; frame_end = 1; frame_len = 0; tick;
        wr_en = 0; frame_end = 0; frame_len = 0;
        check(frame_ok === 1'b1, "long frame tail accept missing");
        expect_level(24);
        check(almost_full === 1'b1 && full === 1'b0, "long frame did not stop at almost-full");
        $display("FRAME sel=%0d 结果=%0s 长度=%0d 起拍=%0d 止拍=%0d 水位前=%0d 水位后=%0d",
            depth_sel, "ACCEPT", 12, start_cycle, cycle, lvl_before, level);
        snap("R32_GREEN");

        // 八拍帧恰好填满
        for (i = 0; i < 8; i = i + 1)
            frame_buf[i] = 8'hC0 + i;
        send_frame(8, 1);
        expect_level(32);
        check(full === 1'b1, "deep long frame did not fill");

        // 满态三拍帧拒收：红态锚点，水位内容不变
        snap("R32_RED_BEFORE");
        frame_buf[0] = 8'hE1; frame_buf[1] = 8'hE2; frame_buf[2] = 8'hE3;
        send_frame(3, 0);
        snap("R32_RED_AFTER");
        expect_level(32);

        // 读腾三格后同帧整进：红转绿；腾格读出的三笔散拍当场核对
        rd_expect(8'h20); rd_expect(8'h21); rd_expect(8'h22);
        expect_level(29);
        send_frame(3, 1);
        expect_level(32);

        // 整包序核对：剩余 9 散拍 + 12 长帧 + 8 长帧 +（拒收三拍不入）+ 3 整帧
        for (i = 3; i < 12; i = i + 1)
            rd_expect(8'h20 + i);
        for (i = 0; i < 12; i = i + 1)
            rd_expect(8'hA0 + i);
        for (i = 0; i < 8; i = i + 1)
            rd_expect(8'hC0 + i);
        rd_expect(8'hE1); rd_expect(8'hE2); rd_expect(8'hE3);
        tick; expect_level(0);
        check(empty === 1'b1, "empty low after drain");
        // 空读抑制
        rd_en = 1; tick; rd_en = 0; expect_level(0);

        if (fail == 0) $display("PASS all");
        else $display("FAIL count=%0d", fail);
        $display("END ringfifo tb");
        $finish;
    end
endmodule
