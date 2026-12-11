
`timescale 1ns/1ps

module tb_multi;

    parameter NP = 5;
    parameter NARROW_W = 64;
    parameter WIDE_W = 512;

    parameter NFW = 13 + NARROW_W;
    parameter WFW = 13 + WIDE_W;

    reg clk_i;
    reg rst_ni;

    reg [2:0] my_x_i, my_y_i;

    // Request interface
    reg [NP-1:0] req_in_valid_i;
    wire [NP-1:0] req_in_ready_o;
    reg [NP*NFW-1:0] req_in_flit_i;
    wire [NP-1:0] req_out_valid_o;
    reg [NP-1:0] req_out_ready_i;
    wire [NP*NFW-1:0] req_out_flit_o;

    // Response interface
    reg [NP-1:0] rsp_in_valid_i;
    wire [NP-1:0] rsp_in_ready_o;
    reg [NP*NFW-1:0] rsp_in_flit_i;
    wire [NP-1:0] rsp_out_valid_o;
    reg [NP-1:0] rsp_out_ready_i;
    wire [NP*NFW-1:0] rsp_out_flit_o;

    // Wide interface
    reg [NP-1:0] wide_in_valid_i;
    wire [NP-1:0] wide_in_ready_o;
    reg [NP*WFW-1:0] wide_in_flit_i;
    wire [NP-1:0] wide_out_valid_o;
    reg [NP-1:0] wide_out_ready_i;
    wire [NP*WFW-1:0] wide_out_flit_o;

    integer test_count;
    integer j;

    reg [NFW-1:0] expected_req;
    reg [NFW-1:0] expected_rsp;
    reg [WFW-1:0] expected_wide;

    // Device Under Test
    floo_router_multi #(
        .NARROW_W(NARROW_W),
        .WIDE_W(WIDE_W)
    ) dut (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .my_x_i(my_x_i),
        .my_y_i(my_y_i),

        .req_in_valid_i(req_in_valid_i),
        .req_in_ready_o(req_in_ready_o),
        .req_in_flit_i(req_in_flit_i),
        .req_out_valid_o(req_out_valid_o),
        .req_out_ready_i(req_out_ready_i),
        .req_out_flit_o(req_out_flit_o),

        .rsp_in_valid_i(rsp_in_valid_i),
        .rsp_in_ready_o(rsp_in_ready_o),
        .rsp_in_flit_i(rsp_in_flit_i),
        .rsp_out_valid_o(rsp_out_valid_o),
        .rsp_out_ready_i(rsp_out_ready_i),
        .rsp_out_flit_o(rsp_out_flit_o),

        .wide_in_valid_i(wide_in_valid_i),
        .wide_in_ready_o(wide_in_ready_o),
        .wide_in_flit_i(wide_in_flit_i),
        .wide_out_valid_o(wide_out_valid_o),
        .wide_out_ready_i(wide_out_ready_i),
        .wide_out_flit_o(wide_out_flit_o)
    );

    // 100 MHz clock
    initial begin
        clk_i = 0;
        forever #5 clk_i = ~clk_i;
    end

    // ------------------------------------------------
    // Request-router transaction task
    // ------------------------------------------------
    // Sends one flit through Local input and checks
    // the selected output and exact flit contents.
    //
    // stall_cycles = 0: normal transfer
    // stall_cycles > 0: apply output back-pressure

    task automatic send_req_check(
        input [2:0] dx,
        input [2:0] dy,
        input [63:0] payload,
        input tail,
        input integer expected_port,
        input integer stall_cycles
    );

        reg [NFW-1:0] flit;
        integer s;

        begin
            flit = {
                payload,
                6'd1,
                tail,
                dy,
                dx
            };

            @(negedge clk_i);

            req_out_ready_i = 5'b11111;

            if (stall_cycles > 0)
                req_out_ready_i[expected_port] = 0;

            req_in_flit_i[0 +: NFW] = flit;
            req_in_valid_i[0] = 1;

            // Wait for input handshake
            while (!req_in_ready_o[0])
                @(negedge clk_i);

            @(posedge clk_i);
            @(negedge clk_i);

            req_in_valid_i[0] = 0;

            // Wait for expected output
            wait (req_out_valid_o[expected_port] === 1'b1);

            if (req_out_flit_o[
                expected_port*NFW +: NFW
            ] !== flit)
                $fatal(1,
                    "DATA ERROR: output port %0d",
                    expected_port);

            // Back-pressure stability check
            for (s = 0; s < stall_cycles; s = s + 1) begin
                @(posedge clk_i);
                #1;

                if (!req_out_valid_o[expected_port])
                    $fatal(1,
                        "BACKPRESSURE ERROR: valid dropped");

                if (req_out_flit_o[
                    expected_port*NFW +: NFW
                ] !== flit)
                    $fatal(1,
                        "BACKPRESSURE ERROR: data changed");
            end

            // Release output
            @(negedge clk_i);
            req_out_ready_i[expected_port] = 1;

            @(posedge clk_i);
            @(negedge clk_i);

            test_count = test_count + 1;

            $display(
                "Request test PASS: destination=(%0d,%0d), output=%0d",
                dx, dy, expected_port
            );
        end
    endtask


    // ------------------------------------------------
    // Main verification sequence
    // ------------------------------------------------

    initial begin

        test_count = 0;

        rst_ni = 0;
        my_x_i = 0;
        my_y_i = 0;

        req_in_valid_i = 0;
        req_in_flit_i = 0;
        req_out_ready_i = 5'b11111;

        rsp_in_valid_i = 0;
        rsp_in_flit_i = 0;
        rsp_out_ready_i = 5'b11111;

        wide_in_valid_i = 0;
        wide_in_flit_i = 0;
        wide_out_ready_i = 5'b11111;

        // Expected simultaneous-test flits
        expected_req =
            {64'h123456789ABCDEF0,
             6'd1, 1'b1, 3'd0, 3'd1};

        expected_rsp =
            {64'hFEDCBA9876543210,
             6'd2, 1'b1, 3'd0, 3'd1};

        expected_wide =
            {256'h123456789ABCDEF0123456789ABCDEF0,
             256'hFEDCBA9876543210FEDCBA9876543210,
             6'd3, 1'b1, 3'd0, 3'd1};

        // Consolidated waveform
        $dumpfile("../Documentation/Waveforms/multi_router.vcd");
        $dumpvars(0, tb_multi);

        // Reset
        #20;
        rst_ni = 1;

        // ============================================
        // TEST 1: Simultaneous operation of 3 routers
        // ============================================

        $display("\nTEST 1: Simultaneous router operation");

        #20;
        @(negedge clk_i);

        req_in_flit_i[0 +: NFW] = expected_req;
        rsp_in_flit_i[0 +: NFW] = expected_rsp;
        wide_in_flit_i[0 +: WFW] = expected_wide;

        req_in_valid_i[0] = 1;
        rsp_in_valid_i[0] = 1;
        wide_in_valid_i[0] = 1;

        @(posedge clk_i);
        @(negedge clk_i);

        req_in_valid_i[0] = 0;
        rsp_in_valid_i[0] = 0;
        wide_in_valid_i[0] = 0;

        // All three should route to East (port 2)
        if (!req_out_valid_o[2])
            $fatal(1, "Request output missing");

        if (!rsp_out_valid_o[2])
            $fatal(1, "Response output missing");

        if (!wide_out_valid_o[2])
            $fatal(1, "Wide output missing");

        if (req_out_flit_o[2*NFW +: NFW] !== expected_req)
            $fatal(1, "Request data mismatch");

        if (rsp_out_flit_o[2*NFW +: NFW] !== expected_rsp)
            $fatal(1, "Response data mismatch");

        if (wide_out_flit_o[2*WFW +: WFW] !== expected_wide)
            $fatal(1, "Wide data mismatch");

        @(posedge clk_i);
        @(negedge clk_i);

        test_count = test_count + 3;

        $display("Request router PASS");
        $display("Response router PASS");
        $display("Wide router PASS");


        // ============================================
        // TEST 2: All five routing destinations
        // Router coordinate = (2,2)
        // ============================================

        $display("\nTEST 2: XY routing direction checks");

        my_x_i = 2;
        my_y_i = 2;

        // North: destination (2,3)
        send_req_check(
            3'd2, 3'd3,
            64'h1111111111111111,
            1'b1, 1, 0
        );

        // East: destination (3,2)
        send_req_check(
            3'd3, 3'd2,
            64'h2222222222222222,
            1'b1, 2, 0
        );

        // South: destination (2,1)
        send_req_check(
            3'd2, 3'd1,
            64'h3333333333333333,
            1'b1, 3, 0
        );

        // West: destination (1,2)
        send_req_check(
            3'd1, 3'd2,
            64'h4444444444444444,
            1'b1, 4, 0
        );

        // Local: destination (2,2)
        send_req_check(
            3'd2, 3'd2,
            64'h5555555555555555,
            1'b1, 0, 0
        );


        // ============================================
        // TEST 3: Multiple flits / packet ordering
        // Three flits, same input and output.
        // Head=0, Body=0, Tail=1
        // ============================================

        $display("\nTEST 3: Three-flit packet ordering");

        send_req_check(
            3'd3, 3'd2,
            64'hAAAAAAAAAAAAAAAA,
            1'b0, 2, 0
        );

        send_req_check(
            3'd3, 3'd2,
            64'hBBBBBBBBBBBBBBBB,
            1'b0, 2, 0
        );

        send_req_check(
            3'd3, 3'd2,
            64'hCCCCCCCCCCCCCCCC,
            1'b1, 2, 0
        );

        $display("Three-flit packet ordering PASS");


        // ============================================
        // TEST 4: Back-pressure
        // Hold East output not-ready for 3 cycles.
        // ============================================

        $display("\nTEST 4: Output back-pressure");

        send_req_check(
            3'd3, 3'd2,
            64'hDEADBEEF12345678,
            1'b1, 2, 3
        );

        $display("Back-pressure test PASS");


        // ============================================
        // FINAL SUMMARY
        // ============================================

        $display("\n======================================");
        $display("ALL MULTI-ROUTER TESTS PASSED");
        $display("Simultaneous router checks : 3");
        $display("XY routing direction checks: 5");
        $display("Packet flit checks          : 3");
        $display("Back-pressure checks        : 1");
        $display("Total checked transactions  : %0d",
                 test_count);
        $display("======================================");

        $finish;
    end


    // ================================================
    // Simulation timeout
    // ================================================

    initial begin
        #5000;
        $fatal(1, "TEST FAILED: Simulation timeout");
    end

endmodule
