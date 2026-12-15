`timescale 1ns/1ps
module ptp_clock_commands #(
    parameter logic [63:0] NOMINAL_INC_Q32 = 64'd13327413670,
    parameter logic [63:0] RATE_COEFF_Q32 = (NOMINAL_INC_Q32 * 64'd1024 + 64'd7812) / 64'd15625
)(
    input logic clk,rst,
    input logic freq_valid,
    input logic signed [31:0] freq_scaled_ppm,
    input logic step_valid,
    input logic signed [63:0] step_ns,
    output logic rate_valid,
    output logic signed [31:0] rate_adj_q32,
    output logic step_apply, step_busy,overrun,
    output logic signed [47:0] step_seconds,
    output logic signed [31:0] step_remainder
);
    logic signed [63:0] product;
    logic product_valid;
    logic signed [63:0] rounded_product;

    assign rounded_product = (product < 0) ? (product + 64'sd2147483647) : (product + 64'sd2147483648);

    always_ff @(posedge clk) begin
        if (rst) begin
            product <= '0;
            product_valid <= 0;
            rate_valid <= 0;
            rate_adj_q32 <= '0;
        end else begin
            product_valid <= freq_valid;
            if (freq_valid)
                product <= freq_scaled_ppm * $signed(RATE_COEFF_Q32[31:0]);
            rate_valid <= product_valid;
            if (product_valid)
                rate_adj_q32 <= $signed(rounded_product[63:32]);
        end
    end

    logic [63:0] dividend, quotient;
    logic [29:0] remainder;
    logic [30:0] trial, reduced;
    logic [63:0] quotient_next;
    logic [6:0] count;
    logic negative;
    logic dividing;

    assign step_busy = dividing || step_apply;
    assign trial = {remainder,dividend[63]};
    assign reduced = (trial >= 31'd1000000000) ? trial - 31'd1000000000 : trial;
    assign quotient_next = {quotient[62:0],(trial >= 31'd1000000000)};

    always_ff @(posedge clk) begin
        if (rst) begin
            dividend <= 0;
            quotient <= 0;
            remainder <= 0;
            count <= 0;
            negative <= 0;
            dividing <= 0;
            step_apply <= 0;
            overrun <= 0;
            step_seconds <= 0;
            step_remainder <= 0;
        end else begin
            step_apply <= 0;
            if (step_valid && step_busy)
                overrun <= 1;
            if (step_valid && !step_busy) begin
                dividend <= step_ns[63] ? (~$unsigned(step_ns)+64'd1) : $unsigned(step_ns);
                quotient <= 0;
                remainder <= 0;
                count <= 0;
                negative <= step_ns[63];
                dividing <= 1;
            end else if (dividing) begin
                dividend <= {dividend[62:0],1'b0};
                quotient <= quotient_next;
                remainder <= reduced[29:0];
                count <= count + 1'b1;
                if (count == 7'd63) begin
                    step_seconds <= negative ? -$signed(quotient_next[47:0]) : $signed(quotient_next[47:0]);
                    step_remainder <= negative ? -$signed({1'b0,reduced}) : $signed({1'b0,reduced});
                    dividing <= 0;
                    step_apply <= 1;
                end
            end
        end
    end
endmodule
