// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : img32x32_rom
// Author       : Team Spec2Signoff (Tang Primer 25K Interactive AI Demo)
// Created      : 2026-12-12
// Description  : Synchronous 32x32 (1024x8-bit) grayscale MNIST-style digit '8'
//                input image ROM (values 0..120 INT8) fed into the real 4x4
//                systolic_accelerator_top for live 4-channel 3x3 Conv2D.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : None (synchronous ROM read)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module img32x32_rom (
    // Clocks and Resets
    input  wire       i_clk,

    // Control Inputs
    input  wire       i_en,

    // Data Inputs
    input  wire [9:0] i_addr,

    // Data Outputs
    output reg  [7:0] o_pixel
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
// 32x32 = 1024 pixels, positive signed INT8 range [0, 120]

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
reg [7:0] c_rom_data;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// None

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Combinational 1024x8 ROM table (inferred as single pROM/BSRAM by Gowin)
always @(*) begin
    case (i_addr)
        10'd108 : c_rom_data = 8'd23;
        10'd109 : c_rom_data = 8'd52;
        10'd110 : c_rom_data = 8'd71;
        10'd111 : c_rom_data = 8'd81;
        10'd112 : c_rom_data = 8'd81;
        10'd113 : c_rom_data = 8'd71;
        10'd114 : c_rom_data = 8'd52;
        10'd115 : c_rom_data = 8'd23;
        10'd138 : c_rom_data = 8'd47;
        10'd139 : c_rom_data = 8'd96;
        10'd140 : c_rom_data = 8'd120;
        10'd141 : c_rom_data = 8'd120;
        10'd142 : c_rom_data = 8'd120;
        10'd143 : c_rom_data = 8'd120;
        10'd144 : c_rom_data = 8'd120;
        10'd145 : c_rom_data = 8'd120;
        10'd146 : c_rom_data = 8'd120;
        10'd147 : c_rom_data = 8'd120;
        10'd148 : c_rom_data = 8'd96;
        10'd149 : c_rom_data = 8'd47;
        10'd168 : c_rom_data = 8'd17;
        10'd169 : c_rom_data = 8'd84;
        10'd170 : c_rom_data = 8'd120;
        10'd171 : c_rom_data = 8'd120;
        10'd172 : c_rom_data = 8'd120;
        10'd173 : c_rom_data = 8'd120;
        10'd174 : c_rom_data = 8'd120;
        10'd175 : c_rom_data = 8'd120;
        10'd176 : c_rom_data = 8'd120;
        10'd177 : c_rom_data = 8'd120;
        10'd178 : c_rom_data = 8'd120;
        10'd179 : c_rom_data = 8'd120;
        10'd180 : c_rom_data = 8'd120;
        10'd181 : c_rom_data = 8'd120;
        10'd182 : c_rom_data = 8'd84;
        10'd183 : c_rom_data = 8'd17;
        10'd199 : c_rom_data = 8'd17;
        10'd200 : c_rom_data = 8'd94;
        10'd201 : c_rom_data = 8'd120;
        10'd202 : c_rom_data = 8'd120;
        10'd203 : c_rom_data = 8'd120;
        10'd204 : c_rom_data = 8'd120;
        10'd205 : c_rom_data = 8'd120;
        10'd206 : c_rom_data = 8'd120;
        10'd207 : c_rom_data = 8'd109;
        10'd208 : c_rom_data = 8'd109;
        10'd209 : c_rom_data = 8'd120;
        10'd210 : c_rom_data = 8'd120;
        10'd211 : c_rom_data = 8'd120;
        10'd212 : c_rom_data = 8'd120;
        10'd213 : c_rom_data = 8'd120;
        10'd214 : c_rom_data = 8'd120;
        10'd215 : c_rom_data = 8'd94;
        10'd216 : c_rom_data = 8'd17;
        10'd231 : c_rom_data = 8'd76;
        10'd232 : c_rom_data = 8'd120;
        10'd233 : c_rom_data = 8'd120;
        10'd234 : c_rom_data = 8'd120;
        10'd235 : c_rom_data = 8'd120;
        10'd236 : c_rom_data = 8'd105;
        10'd237 : c_rom_data = 8'd50;
        10'd238 : c_rom_data = 8'd8;
        10'd241 : c_rom_data = 8'd8;
        10'd242 : c_rom_data = 8'd50;
        10'd243 : c_rom_data = 8'd105;
        10'd244 : c_rom_data = 8'd120;
        10'd245 : c_rom_data = 8'd120;
        10'd246 : c_rom_data = 8'd120;
        10'd247 : c_rom_data = 8'd120;
        10'd248 : c_rom_data = 8'd76;
        10'd262 : c_rom_data = 8'd33;
        10'd263 : c_rom_data = 8'd120;
        10'd264 : c_rom_data = 8'd120;
        10'd265 : c_rom_data = 8'd120;
        10'd266 : c_rom_data = 8'd120;
        10'd267 : c_rom_data = 8'd97;
        10'd268 : c_rom_data = 8'd20;
        10'd275 : c_rom_data = 8'd20;
        10'd276 : c_rom_data = 8'd97;
        10'd277 : c_rom_data = 8'd120;
        10'd278 : c_rom_data = 8'd120;
        10'd279 : c_rom_data = 8'd120;
        10'd280 : c_rom_data = 8'd120;
        10'd281 : c_rom_data = 8'd33;
        10'd294 : c_rom_data = 8'd58;
        10'd295 : c_rom_data = 8'd120;
        10'd296 : c_rom_data = 8'd120;
        10'd297 : c_rom_data = 8'd120;
        10'd298 : c_rom_data = 8'd120;
        10'd299 : c_rom_data = 8'd47;
        10'd308 : c_rom_data = 8'd47;
        10'd309 : c_rom_data = 8'd120;
        10'd310 : c_rom_data = 8'd120;
        10'd311 : c_rom_data = 8'd120;
        10'd312 : c_rom_data = 8'd120;
        10'd313 : c_rom_data = 8'd58;
        10'd326 : c_rom_data = 8'd67;
        10'd327 : c_rom_data = 8'd120;
        10'd328 : c_rom_data = 8'd120;
        10'd329 : c_rom_data = 8'd120;
        10'd330 : c_rom_data = 8'd120;
        10'd331 : c_rom_data = 8'd29;
        10'd340 : c_rom_data = 8'd29;
        10'd341 : c_rom_data = 8'd120;
        10'd342 : c_rom_data = 8'd120;
        10'd343 : c_rom_data = 8'd120;
        10'd344 : c_rom_data = 8'd120;
        10'd345 : c_rom_data = 8'd67;
        10'd358 : c_rom_data = 8'd58;
        10'd359 : c_rom_data = 8'd120;
        10'd360 : c_rom_data = 8'd120;
        10'd361 : c_rom_data = 8'd120;
        10'd362 : c_rom_data = 8'd120;
        10'd363 : c_rom_data = 8'd47;
        10'd372 : c_rom_data = 8'd47;
        10'd373 : c_rom_data = 8'd120;
        10'd374 : c_rom_data = 8'd120;
        10'd375 : c_rom_data = 8'd120;
        10'd376 : c_rom_data = 8'd120;
        10'd377 : c_rom_data = 8'd58;
        10'd390 : c_rom_data = 8'd33;
        10'd391 : c_rom_data = 8'd120;
        10'd392 : c_rom_data = 8'd120;
        10'd393 : c_rom_data = 8'd120;
        10'd394 : c_rom_data = 8'd120;
        10'd395 : c_rom_data = 8'd97;
        10'd396 : c_rom_data = 8'd20;
        10'd403 : c_rom_data = 8'd20;
        10'd404 : c_rom_data = 8'd97;
        10'd405 : c_rom_data = 8'd120;
        10'd406 : c_rom_data = 8'd120;
        10'd407 : c_rom_data = 8'd120;
        10'd408 : c_rom_data = 8'd120;
        10'd409 : c_rom_data = 8'd33;
        10'd423 : c_rom_data = 8'd76;
        10'd424 : c_rom_data = 8'd120;
        10'd425 : c_rom_data = 8'd120;
        10'd426 : c_rom_data = 8'd120;
        10'd427 : c_rom_data = 8'd120;
        10'd428 : c_rom_data = 8'd105;
        10'd429 : c_rom_data = 8'd50;
        10'd430 : c_rom_data = 8'd8;
        10'd431 : c_rom_data = 8'd3;
        10'd432 : c_rom_data = 8'd3;
        10'd433 : c_rom_data = 8'd8;
        10'd434 : c_rom_data = 8'd50;
        10'd435 : c_rom_data = 8'd105;
        10'd436 : c_rom_data = 8'd120;
        10'd437 : c_rom_data = 8'd120;
        10'd438 : c_rom_data = 8'd120;
        10'd439 : c_rom_data = 8'd120;
        10'd440 : c_rom_data = 8'd76;
        10'd455 : c_rom_data = 8'd17;
        10'd456 : c_rom_data = 8'd94;
        10'd457 : c_rom_data = 8'd120;
        10'd458 : c_rom_data = 8'd120;
        10'd459 : c_rom_data = 8'd120;
        10'd460 : c_rom_data = 8'd120;
        10'd461 : c_rom_data = 8'd120;
        10'd462 : c_rom_data = 8'd120;
        10'd463 : c_rom_data = 8'd118;
        10'd464 : c_rom_data = 8'd118;
        10'd465 : c_rom_data = 8'd120;
        10'd466 : c_rom_data = 8'd120;
        10'd467 : c_rom_data = 8'd120;
        10'd468 : c_rom_data = 8'd120;
        10'd469 : c_rom_data = 8'd120;
        10'd470 : c_rom_data = 8'd120;
        10'd471 : c_rom_data = 8'd94;
        10'd472 : c_rom_data = 8'd17;
        10'd488 : c_rom_data = 8'd18;
        10'd489 : c_rom_data = 8'd84;
        10'd490 : c_rom_data = 8'd120;
        10'd491 : c_rom_data = 8'd120;
        10'd492 : c_rom_data = 8'd120;
        10'd493 : c_rom_data = 8'd120;
        10'd494 : c_rom_data = 8'd120;
        10'd495 : c_rom_data = 8'd120;
        10'd496 : c_rom_data = 8'd120;
        10'd497 : c_rom_data = 8'd120;
        10'd498 : c_rom_data = 8'd120;
        10'd499 : c_rom_data = 8'd120;
        10'd500 : c_rom_data = 8'd120;
        10'd501 : c_rom_data = 8'd120;
        10'd502 : c_rom_data = 8'd84;
        10'd503 : c_rom_data = 8'd18;
        10'd519 : c_rom_data = 8'd45;
        10'd520 : c_rom_data = 8'd103;
        10'd521 : c_rom_data = 8'd120;
        10'd522 : c_rom_data = 8'd120;
        10'd523 : c_rom_data = 8'd120;
        10'd524 : c_rom_data = 8'd120;
        10'd525 : c_rom_data = 8'd120;
        10'd526 : c_rom_data = 8'd120;
        10'd527 : c_rom_data = 8'd120;
        10'd528 : c_rom_data = 8'd120;
        10'd529 : c_rom_data = 8'd120;
        10'd530 : c_rom_data = 8'd120;
        10'd531 : c_rom_data = 8'd120;
        10'd532 : c_rom_data = 8'd120;
        10'd533 : c_rom_data = 8'd120;
        10'd534 : c_rom_data = 8'd120;
        10'd535 : c_rom_data = 8'd103;
        10'd536 : c_rom_data = 8'd45;
        10'd550 : c_rom_data = 8'd51;
        10'd551 : c_rom_data = 8'd117;
        10'd552 : c_rom_data = 8'd120;
        10'd553 : c_rom_data = 8'd120;
        10'd554 : c_rom_data = 8'd120;
        10'd555 : c_rom_data = 8'd120;
        10'd556 : c_rom_data = 8'd120;
        10'd557 : c_rom_data = 8'd120;
        10'd558 : c_rom_data = 8'd110;
        10'd559 : c_rom_data = 8'd97;
        10'd560 : c_rom_data = 8'd97;
        10'd561 : c_rom_data = 8'd110;
        10'd562 : c_rom_data = 8'd120;
        10'd563 : c_rom_data = 8'd120;
        10'd564 : c_rom_data = 8'd120;
        10'd565 : c_rom_data = 8'd120;
        10'd566 : c_rom_data = 8'd120;
        10'd567 : c_rom_data = 8'd120;
        10'd568 : c_rom_data = 8'd117;
        10'd569 : c_rom_data = 8'd51;
        10'd581 : c_rom_data = 8'd35;
        10'd582 : c_rom_data = 8'd107;
        10'd583 : c_rom_data = 8'd120;
        10'd584 : c_rom_data = 8'd120;
        10'd585 : c_rom_data = 8'd120;
        10'd586 : c_rom_data = 8'd120;
        10'd587 : c_rom_data = 8'd120;
        10'd588 : c_rom_data = 8'd74;
        10'd589 : c_rom_data = 8'd31;
        10'd594 : c_rom_data = 8'd31;
        10'd595 : c_rom_data = 8'd74;
        10'd596 : c_rom_data = 8'd120;
        10'd597 : c_rom_data = 8'd120;
        10'd598 : c_rom_data = 8'd120;
        10'd599 : c_rom_data = 8'd120;
        10'd600 : c_rom_data = 8'd120;
        10'd601 : c_rom_data = 8'd107;
        10'd602 : c_rom_data = 8'd35;
        10'd613 : c_rom_data = 8'd75;
        10'd614 : c_rom_data = 8'd120;
        10'd615 : c_rom_data = 8'd120;
        10'd616 : c_rom_data = 8'd120;
        10'd617 : c_rom_data = 8'd120;
        10'd618 : c_rom_data = 8'd117;
        10'd619 : c_rom_data = 8'd50;
        10'd628 : c_rom_data = 8'd50;
        10'd629 : c_rom_data = 8'd117;
        10'd630 : c_rom_data = 8'd120;
        10'd631 : c_rom_data = 8'd120;
        10'd632 : c_rom_data = 8'd120;
        10'd633 : c_rom_data = 8'd120;
        10'd634 : c_rom_data = 8'd75;
        10'd644 : c_rom_data = 8'd23;
        10'd645 : c_rom_data = 8'd101;
        10'd646 : c_rom_data = 8'd120;
        10'd647 : c_rom_data = 8'd120;
        10'd648 : c_rom_data = 8'd120;
        10'd649 : c_rom_data = 8'd120;
        10'd650 : c_rom_data = 8'd71;
        10'd661 : c_rom_data = 8'd71;
        10'd662 : c_rom_data = 8'd120;
        10'd663 : c_rom_data = 8'd120;
        10'd664 : c_rom_data = 8'd120;
        10'd665 : c_rom_data = 8'd120;
        10'd666 : c_rom_data = 8'd101;
        10'd667 : c_rom_data = 8'd23;
        10'd676 : c_rom_data = 8'd33;
        10'd677 : c_rom_data = 8'd113;
        10'd678 : c_rom_data = 8'd120;
        10'd679 : c_rom_data = 8'd120;
        10'd680 : c_rom_data = 8'd120;
        10'd681 : c_rom_data = 8'd120;
        10'd682 : c_rom_data = 8'd50;
        10'd693 : c_rom_data = 8'd50;
        10'd694 : c_rom_data = 8'd120;
        10'd695 : c_rom_data = 8'd120;
        10'd696 : c_rom_data = 8'd120;
        10'd697 : c_rom_data = 8'd120;
        10'd698 : c_rom_data = 8'd113;
        10'd699 : c_rom_data = 8'd33;
        10'd708 : c_rom_data = 8'd29;
        10'd709 : c_rom_data = 8'd108;
        10'd710 : c_rom_data = 8'd120;
        10'd711 : c_rom_data = 8'd120;
        10'd712 : c_rom_data = 8'd120;
        10'd713 : c_rom_data = 8'd120;
        10'd714 : c_rom_data = 8'd59;
        10'd725 : c_rom_data = 8'd59;
        10'd726 : c_rom_data = 8'd120;
        10'd727 : c_rom_data = 8'd120;
        10'd728 : c_rom_data = 8'd120;
        10'd729 : c_rom_data = 8'd120;
        10'd730 : c_rom_data = 8'd108;
        10'd731 : c_rom_data = 8'd29;
        10'd740 : c_rom_data = 8'd10;
        10'd741 : c_rom_data = 8'd88;
        10'd742 : c_rom_data = 8'd120;
        10'd743 : c_rom_data = 8'd120;
        10'd744 : c_rom_data = 8'd120;
        10'd745 : c_rom_data = 8'd120;
        10'd746 : c_rom_data = 8'd96;
        10'd747 : c_rom_data = 8'd26;
        10'd756 : c_rom_data = 8'd26;
        10'd757 : c_rom_data = 8'd96;
        10'd758 : c_rom_data = 8'd120;
        10'd759 : c_rom_data = 8'd120;
        10'd760 : c_rom_data = 8'd120;
        10'd761 : c_rom_data = 8'd120;
        10'd762 : c_rom_data = 8'd88;
        10'd763 : c_rom_data = 8'd10;
        10'd773 : c_rom_data = 8'd53;
        10'd774 : c_rom_data = 8'd120;
        10'd775 : c_rom_data = 8'd120;
        10'd776 : c_rom_data = 8'd120;
        10'd777 : c_rom_data = 8'd120;
        10'd778 : c_rom_data = 8'd120;
        10'd779 : c_rom_data = 8'd94;
        10'd780 : c_rom_data = 8'd38;
        10'd787 : c_rom_data = 8'd38;
        10'd788 : c_rom_data = 8'd94;
        10'd789 : c_rom_data = 8'd120;
        10'd790 : c_rom_data = 8'd120;
        10'd791 : c_rom_data = 8'd120;
        10'd792 : c_rom_data = 8'd120;
        10'd793 : c_rom_data = 8'd120;
        10'd794 : c_rom_data = 8'd53;
        10'd805 : c_rom_data = 8'd5;
        10'd806 : c_rom_data = 8'd75;
        10'd807 : c_rom_data = 8'd120;
        10'd808 : c_rom_data = 8'd120;
        10'd809 : c_rom_data = 8'd120;
        10'd810 : c_rom_data = 8'd120;
        10'd811 : c_rom_data = 8'd120;
        10'd812 : c_rom_data = 8'd120;
        10'd813 : c_rom_data = 8'd93;
        10'd814 : c_rom_data = 8'd66;
        10'd815 : c_rom_data = 8'd51;
        10'd816 : c_rom_data = 8'd51;
        10'd817 : c_rom_data = 8'd66;
        10'd818 : c_rom_data = 8'd93;
        10'd819 : c_rom_data = 8'd120;
        10'd820 : c_rom_data = 8'd120;
        10'd821 : c_rom_data = 8'd120;
        10'd822 : c_rom_data = 8'd120;
        10'd823 : c_rom_data = 8'd120;
        10'd824 : c_rom_data = 8'd120;
        10'd825 : c_rom_data = 8'd75;
        10'd826 : c_rom_data = 8'd5;
        10'd838 : c_rom_data = 8'd12;
        10'd839 : c_rom_data = 8'd75;
        10'd840 : c_rom_data = 8'd120;
        10'd841 : c_rom_data = 8'd120;
        10'd842 : c_rom_data = 8'd120;
        10'd843 : c_rom_data = 8'd120;
        10'd844 : c_rom_data = 8'd120;
        10'd845 : c_rom_data = 8'd120;
        10'd846 : c_rom_data = 8'd120;
        10'd847 : c_rom_data = 8'd120;
        10'd848 : c_rom_data = 8'd120;
        10'd849 : c_rom_data = 8'd120;
        10'd850 : c_rom_data = 8'd120;
        10'd851 : c_rom_data = 8'd120;
        10'd852 : c_rom_data = 8'd120;
        10'd853 : c_rom_data = 8'd120;
        10'd854 : c_rom_data = 8'd120;
        10'd855 : c_rom_data = 8'd120;
        10'd856 : c_rom_data = 8'd75;
        10'd857 : c_rom_data = 8'd12;
        10'd872 : c_rom_data = 8'd52;
        10'd873 : c_rom_data = 8'd103;
        10'd874 : c_rom_data = 8'd120;
        10'd875 : c_rom_data = 8'd120;
        10'd876 : c_rom_data = 8'd120;
        10'd877 : c_rom_data = 8'd120;
        10'd878 : c_rom_data = 8'd120;
        10'd879 : c_rom_data = 8'd120;
        10'd880 : c_rom_data = 8'd120;
        10'd881 : c_rom_data = 8'd120;
        10'd882 : c_rom_data = 8'd120;
        10'd883 : c_rom_data = 8'd120;
        10'd884 : c_rom_data = 8'd120;
        10'd885 : c_rom_data = 8'd120;
        10'd886 : c_rom_data = 8'd103;
        10'd887 : c_rom_data = 8'd52;
        10'd905 : c_rom_data = 8'd10;
        10'd906 : c_rom_data = 8'd51;
        10'd907 : c_rom_data = 8'd87;
        10'd908 : c_rom_data = 8'd117;
        10'd909 : c_rom_data = 8'd120;
        10'd910 : c_rom_data = 8'd120;
        10'd911 : c_rom_data = 8'd120;
        10'd912 : c_rom_data = 8'd120;
        10'd913 : c_rom_data = 8'd120;
        10'd914 : c_rom_data = 8'd120;
        10'd915 : c_rom_data = 8'd117;
        10'd916 : c_rom_data = 8'd87;
        10'd917 : c_rom_data = 8'd51;
        10'd918 : c_rom_data = 8'd10;
        10'd940 : c_rom_data = 8'd8;
        10'd941 : c_rom_data = 8'd28;
        10'd942 : c_rom_data = 8'd42;
        10'd943 : c_rom_data = 8'd49;
        10'd944 : c_rom_data = 8'd49;
        10'd945 : c_rom_data = 8'd42;
        10'd946 : c_rom_data = 8'd28;
        10'd947 : c_rom_data = 8'd8;
        default  : c_rom_data = 8'd0;
    endcase
end

// Registered ROM output with clock enable for stall-free AXI-Stream feeding
always @(posedge i_clk) begin
    if (i_en) begin
        o_pixel <= c_rom_data;
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// None

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
