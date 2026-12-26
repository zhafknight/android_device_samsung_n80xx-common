// SPDX-License-Identifier: Apache-2.0
#include "Ecpu.h"
#include "LnavAssembler.h"
#include "Meif.h"
#include "Receiver.h"

#include <gtest/gtest.h>

using namespace bcm47511;

namespace {

uint8_t parity32(uint32_t v) { return static_cast<uint8_t>(__builtin_parity(v)); }

uint32_t encodeLnavWord(uint32_t data24, uint8_t d29Prev, uint8_t d30Prev) {
    const uint32_t w = data24 & 0x00ffffffu;
    const uint8_t p25 = static_cast<uint8_t>(d29Prev ^ parity32(w & 0xec7cd2u));
    const uint8_t p26 = static_cast<uint8_t>(d30Prev ^ parity32(w & 0x763e69u));
    const uint8_t p27 = static_cast<uint8_t>(d29Prev ^ parity32(w & 0xbb1f34u));
    const uint8_t p28 = static_cast<uint8_t>(d30Prev ^ parity32(w & 0x5d8f9au));
    const uint8_t p29 = static_cast<uint8_t>(d30Prev ^ parity32(w & 0xaec7cdu));
    const uint8_t p30 = static_cast<uint8_t>(d29Prev ^ parity32(w & 0x2dea27u));
    const uint32_t rawData = d30Prev ? (w ^ 0x00ffffffu) : w;
    const uint32_t p = (uint32_t(p25) << 5) | (uint32_t(p26) << 4) | (uint32_t(p27) << 3) |
                       (uint32_t(p28) << 2) | (uint32_t(p29) << 1) | uint32_t(p30);
    return (rawData << 6) | p;
}

std::vector<uint8_t> buildSubframeBits(uint32_t zCount, uint8_t sfId, bool invert) {
    uint8_t d29 = 0, d30 = 0;
    std::vector<uint8_t> bits = {d29, d30};
    for (int i = 0; i < 10; ++i) {
        uint32_t data24 = 0x123400u + uint32_t(i);
        if (i == 0) data24 = 0x8b0000u;
        if (i == 1) data24 = ((zCount & 0x1ffffu) << 7) | ((uint32_t(sfId) & 7u) << 2);
        const uint32_t raw = encodeLnavWord(data24, d29, d30);
        for (int b = 29; b >= 0; --b) bits.push_back(static_cast<uint8_t>((raw >> b) & 1u));
        d29 = static_cast<uint8_t>((raw >> 1) & 1u);
        d30 = static_cast<uint8_t>(raw & 1u);
    }
    if (invert) {
        for (auto& b : bits) b ^= 1u;
    }
    return bits;
}

TEST(LnavAssemblerTest, DecodesLiveSubframe) {
    static constexpr char kPrn32[] =
        "1101110100111110011011011110100001101111110110010010011100101110011011011011"
        "1111111111111000001101001111011001010110101100111101001110001100111110000111"
        "1110000111011011000101010100000010010100000010000000101110111111001010101011"
        "10011111100100000000000000000010001000110000001101100101011100110000001011";
    for (const char flip : {0, 1}) {
        LnavAssembler lnav;
        std::optional<DecodedSubframe> sf;
        for (const char* c = kPrn32; *c; ++c) sf = lnav.pushBit(static_cast<uint8_t>((*c - '0') ^ flip));
        ASSERT_TRUE(sf);
        EXPECT_EQ(sf->towEndSeconds, 343596u);
        EXPECT_EQ((sf->data[5] >> 2) & 7, 1);
    }
}

}  // namespace

TEST(Meif, ResetAcknowledgement) {
    const uint8_t ack[] = {0xa5, 0x93, 0, 0, 6, 0, 4, 1, 11, 0, 0xa5, 0x68};
    MeifDecoder decoder;
    std::optional<MeifFrame> frame;
    for (auto byte : ack) frame = decoder.consume(byte);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->type, 0);
    EXPECT_EQ(frame->peerSequence, 1);
    EXPECT_TRUE(frame->payload.empty());
}

TEST(Meif, EscapingAndChecksum) {
    uint8_t bytes[] = {0xa5, 0x93, 2, 0, 8, 0, 1, 0, 0xa5, 0xa5, 0, 0xb0, 0, 0xa5, 0x68};
    MeifDecoder decoder;
    std::optional<MeifFrame> frame;
    for (auto byte : bytes) frame = decoder.consume(byte);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->payload, (std::vector<uint8_t>{0xa5, 0}));
    bytes[11] ^= 1;
    for (auto byte : bytes) EXPECT_FALSE(decoder.consume(byte));
}

TEST(Meif, EcpuTransitionFrameRoundTrip) {
    const auto wire = buildEcpuTransitionFrame();
    MeifDecoder decoder;
    std::optional<MeifFrame> frame;
    for (auto byte : wire) frame = decoder.consume(byte);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->type, 0x0010);
    EXPECT_EQ(frame->sequence, 1);
    ASSERT_GT(frame->payload.size(), 100u);
    EXPECT_EQ(frame->payload[0], 0x11);
    EXPECT_EQ(frame->payload[1], 0x11);
    EXPECT_EQ(frame->payload[6], 0x02);
    EXPECT_EQ(frame->payload[7], 0xdb);
}

TEST(Ecpu, RecordedFrame) {
    uint8_t bytes[] = {0xfe, 0, 0xfd, 0x0f, 0xff, 0x07, 0x06, 0, 0, 1, 0x54, 0xfc};
    EcpuDecoder decoder;
    std::optional<EcpuFrame> frame;
    for (auto byte : bytes) frame = decoder.consume(byte);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->channel, 15);
    EXPECT_EQ(frame->type, 255);
    EXPECT_EQ(frame->sequence, 7);
    EXPECT_EQ(frame->words, (std::vector<uint32_t>{0x01000006}));
    bytes[6] ^= 1;
    for (auto byte : bytes) EXPECT_FALSE(decoder.consume(byte));
}

TEST(Ecpu, EncoderRoundTripAndSeqBuckets) {
    EXPECT_EQ(ecpuSeqBucket(0x00), 0);
    EXPECT_EQ(ecpuSeqBucket(0x38), 0);
    EXPECT_EQ(ecpuSeqBucket(0x3e), 0);
    EXPECT_EQ(ecpuSeqBucket(0x21), 1);
    EXPECT_EQ(ecpuSeqBucket(0x01), 1);
    EXPECT_EQ(ecpuSeqBucket(0x3f), 31);

    EcpuEncoder encoder;
    EcpuDecoder decoder;

    const auto zeroWord = encoder.encode(0x00, 0x00, nullptr, 0);
    EXPECT_EQ(zeroWord.size(), 8u);
    EXPECT_EQ(zeroWord[0], 0xff);
    std::optional<EcpuFrame> parsed0;
    for (auto b : zeroWord) parsed0 = decoder.consume(b);
    ASSERT_TRUE(parsed0);
    EXPECT_EQ(parsed0->channel, 0x00);
    EXPECT_EQ(parsed0->type, 0x00);
    EXPECT_EQ(parsed0->sequence, 0);
    EXPECT_TRUE(parsed0->words.empty());

    const uint32_t words[2] = {0x2a8ae6c4u, 0x069816f9u};
    const auto twoWord = encoder.encode(0x3e, 0x0e, words, 2);
    std::optional<EcpuFrame> parsed2;
    for (auto b : twoWord) parsed2 = decoder.consume(b);
    ASSERT_TRUE(parsed2);
    EXPECT_EQ(parsed2->channel, 0x3e);
    EXPECT_EQ(parsed2->type, 0x0e);
    EXPECT_EQ(parsed2->sequence, 1);
    EXPECT_EQ(parsed2->words, (std::vector<uint32_t>{0x2a8ae6c4u, 0x069816f9u}));
}

TEST(Receiver, FrequencyPlan26MHz) {
    const auto plan = computeFrequencyPlan();
    EXPECT_NEAR(plan.fSample, 79431000.0658, 0.01);
    EXPECT_EQ(plan.reg1b0, 0x203aaed8u);
    EXPECT_EQ(plan.w0If, 0x2a8ae6c4u);
    EXPECT_EQ(plan.w1Ca, 0x069816f9u);
    EXPECT_EQ(plan.w2Code5x, 0x107c396eu);
    EXPECT_EQ(plan.w3, 0x7e0c0400u);
    EXPECT_EQ(plan.w4, 0xffffcb32u);
}

TEST(Receiver, ParseTrackPacketNavBits) {
    EcpuFrame frame{};
    frame.channel = 0x27;
    frame.type = 0x0e;
    frame.words.assign(22, 0u);
    frame.words[0] = 0xda2ce3b5u;
    frame.words[2] = 0xf0e2ff2cu;
    frame.words[3] = 0x8000c7d8u;
    frame.words[14] = 0x80000001u;
    frame.words[15] = 0x00020001u;

    const auto pkt = parseTrackPacket(frame);
    ASSERT_TRUE(pkt);
    EXPECT_EQ(pkt->hsClk, 0xda2ce3b5u);
    ASSERT_TRUE(pkt->hasBits);
    EXPECT_EQ(pkt->bits[0], 1u);
    EXPECT_EQ(pkt->bits[1], 0u);
    EXPECT_EQ(pkt->bits[31], 1u);
    EXPECT_EQ(pkt->bits[32], 1u);
    EXPECT_EQ(pkt->bits[49], 1u);
    ASSERT_TRUE(pkt->cn0DbHz);
    EXPECT_NEAR(*pkt->cn0DbHz, 36.9f, 0.1f);

    frame.words.resize(24);
    frame.words[16] = frame.words[14];
    frame.words[17] = frame.words[15];
    frame.words[14] = frame.words[15] = 0u;
    frame.words[3] = 0xa4a552e1u;
    const auto longPkt = parseTrackPacket(frame);
    ASSERT_TRUE(longPkt);
    EXPECT_EQ(longPkt->bits[0], 1u);
    EXPECT_EQ(longPkt->bits[49], 1u);
    EXPECT_FALSE(longPkt->cn0DbHz);
}

TEST(LnavAssembler, NormalAndInvertedSubframes) {
    for (bool invert : {false, true}) {
        LnavAssembler assembler;
        const auto bits = buildSubframeBits(12345, 2, invert);
        std::optional<DecodedSubframe> decoded;
        for (uint8_t b : bits) decoded = assembler.pushBit(b);
        ASSERT_TRUE(decoded);
        EXPECT_EQ(decoded->subframeId, 2u);
        EXPECT_EQ(decoded->towEndSeconds, 12345u * 6u);
        EXPECT_EQ(decoded->data[0], 0x8bu);
        EXPECT_TRUE(assembler.hasTowSync());
        EXPECT_DOUBLE_EQ(assembler.currentTransmitSeconds(), 12345.0 * 6.0);
    }

    LnavAssembler corrupted;
    auto bad = buildSubframeBits(12345, 1, false);
    bad[100] ^= 1u;
    std::optional<DecodedSubframe> none;
    for (uint8_t b : bad) none = corrupted.pushBit(b);
    EXPECT_FALSE(none);
    EXPECT_FALSE(corrupted.hasTowSync());
}

TEST(CodeLoop, PullsInAndTracksDrift) {
    CodeLoop loop;
    std::array<double, 3> pipe{};
    double offset = 0.5;
    for (int i = 0; i < 300; ++i) {
        offset += 0.003 - pipe[2];
        const int32_t units = loop.update(offset + (i % 2 ? 0.03 : -0.03), true);
        pipe = {units / CodeLoop::kUnitsPerChip, pipe[0], pipe[1]};
        if (i > 40) {
            EXPECT_LT(std::abs(offset), 0.06) << i;
            EXPECT_LT(std::abs(loop.offsetChips() - offset), 0.03) << i;
        }
    }
}

TEST(CodeLoop, HoldsWithoutSignal) {
    CodeLoop loop;
    for (int i = 0; i < 20; ++i) loop.update(0.0, true);
    for (int i = 0; i < 20; ++i) EXPECT_EQ(loop.update(0.9, false), 0);
}

TEST(Receiver, NmeaChecksum) {
    EXPECT_EQ(formatNmeaSentence("GPGGA,000000.00,0000.0000,N,00000.0000,E,1,04,1.5,0.0,M,0.0,M,,"),
              "$GPGGA,000000.00,0000.0000,N,00000.0000,E,1,04,1.5,0.0,M,0.0,M,,*5C\r\n");
}
