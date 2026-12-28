// SPDX-License-Identifier: Apache-2.0
#include "GpsPosition.h"
#include "Lnav.h"
#include <gtest/gtest.h>
#include <cmath>

using namespace bcm47511::navigation;

TEST(GpsPosition, SurveyStation0759) {
    // GSI Japan, 2005-04-02, RTKLIB test/data/rinex/07590920.05{o,n}.
    const std::vector<Ephemeris> ephemerides = {
        {3,
         0,
         796435200.0,
         796435200.0,
         4,
         5153.73074913,
         0.00673579110298,
         2.47111681993,
         5.37665245659e-09,
         0.603898968759,
         0.535493192938,
         -8.27891621924e-09,
         0.927433799889,
         -1.52506354767e-10,
         1.01886689663e-06,
         7.56420195103e-06,
         215.875,
         19.6875,
         -1.00582838058e-07,
         -6.51925802231e-08,
         9.67308878899e-05,
         3.06954461848e-12,
         0.0,
         -4.19095158577e-09},
        {7,
         0,
         796435200.0,
         796435200.0,
         4,
         5153.69632912,
         0.0130886412226,
         2.66682489022,
         5.03128116947e-09,
         -1.80473883341,
         0.563589871757,
         -7.89961518421e-09,
         0.936522708033,
         -1.74650127693e-10,
         1.0933727026e-06,
         7.61635601521e-06,
         216.5,
         21.90625,
         1.30385160446e-07,
         -1.02445483208e-07,
         -0.000136052723974,
         -3.3878677641e-11,
         0.0,
         -2.32830643654e-09},
        {8,
         0,
         796435200.0,
         796435200.0,
         4,
         5153.7504425,
         0.00915342429653,
         0.591378936941,
         4.23053325704e-09,
         2.53625133392,
         -1.43955484305,
         -7.94640264701e-09,
         0.967647255695,
         1.3929152276e-10,
         -5.15207648277e-06,
         8.42288136482e-06,
         219.71875,
         -94.875,
         7.264316082e-08,
         -1.09896063805e-07,
         -2.51312740147e-05,
         -1.02318153949e-12,
         0.0,
         -3.72529029846e-09},
        {11,
         0,
         796435200.0,
         796435200.0,
         4,
         5153.6756134,
         0.00410808157176,
         1.06311986867,
         5.82238524061e-09,
         0.236290636419,
         1.54329382971,
         -8.61714433142e-09,
         0.902253135196,
         -3.15013126695e-10,
         3.59117984772e-06,
         7.57537782192e-06,
         202.1875,
         70.4375,
         4.47034835815e-08,
         1.30385160446e-08,
         0.000210135709494,
         3.97903932026e-12,
         0.0,
         -1.210719347e-08},
        {19,
         0,
         796435200.0,
         796435200.0,
         4,
         5153.66371536,
         0.00316327926703,
         -1.98024501004,
         4.63840743592e-09,
         -1.71212204425,
         0.673688760172,
         -7.89818610514e-09,
         0.959538528997,
         -1.82150447503e-10,
         1.58883631229e-06,
         7.71321356297e-06,
         227.875,
         29.84375,
         9.87201929092e-08,
         5.02914190292e-08,
         -1.7462298274e-05,
         -9.09494701773e-13,
         0.0,
         -1.44354999065e-08},
        {20,
         0,
         796435184.0,
         796435184.0,
         4,
         5153.75221825,
         0.00256559683476,
         -1.36040329757,
         4.57054749603e-09,
         1.39832289637,
         2.70522123647,
         -8.26641599616e-09,
         0.96193798675,
         6.78599676451e-11,
         3.52039933205e-06,
         3.62657010555e-06,
         313.9375,
         66.4375,
         3.91155481339e-08,
         5.58793544769e-09,
         -7.53630883992e-05,
         2.27373675443e-12,
         0.0,
         -6.98491930962e-09},
        {24,
         0,
         796435184.0,
         796435184.0,
         4,
         5153.60288239,
         0.00868294376414,
         1.3802037782,
         4.26374890949e-09,
         -1.17736449284,
         1.71601921559,
         -7.85925635682e-09,
         0.965266831969,
         -2.20009163665e-10,
         4.23565506935e-06,
         8.06152820587e-06,
         223.5,
         84.5,
         1.34110450745e-07,
         -2.16066837311e-07,
         5.96884638071e-06,
         2.95585778076e-12,
         0.0,
         -1.39698386192e-09},
        {28,
         0,
         796435200.0,
         796435200.0,
         4,
         5153.63712311,
         0.00998327450361,
         -1.94244752248,
         4.51304504878e-09,
         -2.33674473247,
         -0.415668443311,
         -7.69317765048e-09,
         0.959652423021,
         3.07155662016e-10,
         -1.19023025036e-06,
         8.2403421402e-06,
         219.3125,
         -21.1875,
         1.06170773506e-07,
         -1.34110450745e-07,
         4.68660145998e-05,
         -1.13686837722e-13,
         0.0,
         -1.02445483208e-08},
    };
    const std::vector<Observation> observations = {
        {3, 24767686.375}, {7, 24361933.475}, {8, 23407378.219},  {11, 20311445.258},
        {19, 22613015.95}, {20, 21565852.19}, {24, 22276378.821}, {28, 21543408.487}};
    const Ionosphere ion{{1.1180E-08, 1.4900E-08, -5.9600E-08, -5.9600E-08},
                         {8.8060E+04, 1.6380E+04, -1.9660E+05, -1.3110E+05}};
    constexpr double time = 796435200.0;
    const auto result = solveGpsL1(time, observations, ephemerides, ion);
    ASSERT_TRUE(result);
    const auto& xyz = result->ecefMeters;
    EXPECT_LT(std::hypot(xyz[0] + 3976219.5082, xyz[1] - 3382372.5671, xyz[2] - 3652512.9849),
              10.0);
    EXPECT_FALSE(solveGpsL1(time + 604800.0, observations, ephemerides, ion));
    EXPECT_FALSE(solveGpsL1(time, {}, ephemerides, ion));
}

TEST(GpsPosition, BroadcastSubframes) {
    // Recorded u-blox observations and LNAV words, RTKLIB ubx_20080526.ubx.
    GpsNavigation navigation;
    navigation.ingestSubframe(5, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                  0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                  0xf7, 0x2f, 0x1a, 0x5e, 0x00, 0x00, 0x4b, 0x66, 0x69, 0xcd},
                              895816775.999);
    navigation.ingestSubframe(5, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x2f, 0xf7, 0xa7, 0x36,
                                  0xb5, 0xdb, 0x2c, 0x7d, 0x29, 0xf9, 0x12, 0x04, 0x7c, 0x8d,
                                  0xe4, 0x11, 0x8c, 0xa1, 0x0c, 0xbc, 0x95, 0x1a, 0x5e, 0x7f},
                              895816781.999);
    navigation.ingestSubframe(5, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0xff, 0xde, 0xa0, 0x5d,
                                  0xbb, 0xea, 0x00, 0x5b, 0x26, 0x67, 0x94, 0xad, 0x1a, 0xb3,
                                  0x31, 0xd4, 0x61, 0xdd, 0xff, 0xa5, 0x2f, 0x2f, 0x07, 0x68},
                              895816787.999);
    navigation.ingestSubframe(9, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                  0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                  0xf4, 0x16, 0x1a, 0x5e, 0x00, 0x00, 0x0f, 0x10, 0x89, 0x47},
                              895816775.999);
    navigation.ingestSubframe(9, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x16, 0xfa, 0xd2, 0x2f,
                                  0xe8, 0x08, 0xa0, 0x72, 0x88, 0xfb, 0x15, 0x0a, 0x2f, 0x97,
                                  0x75, 0x09, 0x58, 0xa1, 0x0d, 0x57, 0xa3, 0x1a, 0x5e, 0x4e},
                              895816781.999);
    navigation.ingestSubframe(9, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0xff, 0x65, 0x77, 0xf3,
                                  0x40, 0x9d, 0x00, 0x07, 0x27, 0x96, 0x35, 0x7c, 0x25, 0xc4,
                                  0x39, 0x33, 0x12, 0x6c, 0xff, 0xa3, 0x24, 0x16, 0x01, 0x66},
                              895816787.999);
    navigation.ingestSubframe(12, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xe7, 0x6e, 0x1a, 0x5e, 0x00, 0x00, 0x02, 0xd0, 0xf1, 0x45},
                              895816775.999);
    navigation.ingestSubframe(12, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x6e, 0xf7, 0xd3, 0x30,
                                   0xee, 0x3b, 0x21, 0xda, 0x73, 0xf8, 0xd8, 0x01, 0xc3, 0x09,
                                   0x4b, 0x12, 0x46, 0xa1, 0x0c, 0xdd, 0x70, 0x1a, 0x5e, 0x7f},
                              895816781.999);
    navigation.ingestSubframe(12, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0x00, 0x25, 0xa4, 0x2b,
                                   0x67, 0x56, 0xff, 0xf0, 0x27, 0x45, 0x12, 0xe3, 0x1b, 0x31,
                                   0xd8, 0xe8, 0x4b, 0x88, 0xff, 0xa9, 0xa5, 0x6e, 0x07, 0xba},
                              895816787.999);
    navigation.ingestSubframe(14, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xed, 0x1a, 0x1a, 0x5e, 0x00, 0x00, 0x25, 0xdd, 0x93, 0x2b},
                              895816775.999);
    navigation.ingestSubframe(14, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x1a, 0x07, 0x34, 0x28,
                                   0x02, 0x87, 0x94, 0x7b, 0xad, 0x06, 0x6d, 0x01, 0xe4, 0xe1,
                                   0x68, 0x0a, 0x9e, 0xa1, 0x0d, 0x92, 0x73, 0x1a, 0x5e, 0x7f},
                              895816781.999);
    navigation.ingestSubframe(14, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0xff, 0xf3, 0x4f, 0xf8,
                                   0xec, 0x35, 0x00, 0x24, 0x28, 0x4c, 0x0d, 0x40, 0x25, 0x2d,
                                   0xa7, 0xf3, 0x32, 0x57, 0xff, 0xab, 0xc9, 0x1a, 0x09, 0xa3},
                              895816787.999);
    navigation.ingestSubframe(15, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x51, 0x00, 0x65,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xeb, 0x5e, 0x1a, 0x5e, 0x00, 0xff, 0xcd, 0xf0, 0xb4, 0xdc},
                              895816775.999);
    navigation.ingestSubframe(15, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x5e, 0x07, 0x38, 0x30,
                                   0xb9, 0xad, 0xfd, 0x15, 0x83, 0x06, 0x85, 0x00, 0x52, 0xec,
                                   0x30, 0x0a, 0xb8, 0xa1, 0x0d, 0x4b, 0x2a, 0x1a, 0x5e, 0x7c},
                              895816781.999);
    navigation.ingestSubframe(15, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0x00, 0x0f, 0x4e, 0x4c,
                                   0xe7, 0xa8, 0x00, 0x08, 0x27, 0x02, 0x59, 0xa0, 0x22, 0xe3,
                                   0xcc, 0x10, 0x66, 0x84, 0xff, 0xa6, 0x22, 0x5e, 0x06, 0xbb},
                              895816787.999);
    navigation.ingestSubframe(18, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xe9, 0x3a, 0x1a, 0x5e, 0x00, 0x00, 0x22, 0xe9, 0x2a, 0xa9},
                              895816775.999);
    navigation.ingestSubframe(18, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x3a, 0x05, 0x7d, 0x32,
                                   0x3f, 0xd9, 0x98, 0xb1, 0xe3, 0x04, 0x88, 0x04, 0xc3, 0x40,
                                   0x43, 0x11, 0x73, 0xa1, 0x0d, 0x84, 0xb3, 0x1a, 0x5e, 0x7f},
                              895816781.999);
    navigation.ingestSubframe(18, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0x00, 0x9c, 0x25, 0x90,
                                   0x2c, 0xcf, 0x00, 0x46, 0x26, 0x9e, 0xc0, 0xff, 0x1a, 0xf1,
                                   0x99, 0xb0, 0x06, 0x2a, 0xff, 0xa7, 0x51, 0x3a, 0xee, 0xe3},
                              895816787.999);
    navigation.ingestSubframe(22, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xd9, 0x2b, 0x1a, 0x5e, 0x00, 0x00, 0x01, 0x1b, 0xb0, 0xaf},
                              895816775.999);
    navigation.ingestSubframe(22, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x2b, 0x06, 0xe0, 0x31,
                                   0xda, 0xa3, 0xc5, 0x22, 0x3b, 0x05, 0xcd, 0x02, 0x75, 0x5c,
                                   0x3a, 0x12, 0x50, 0xa1, 0x0d, 0x56, 0x00, 0x1a, 0x5e, 0x7f},
                              895816781.999);
    navigation.ingestSubframe(22, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0x00, 0x37, 0x25, 0xd3,
                                   0xec, 0xc2, 0xff, 0xd1, 0x26, 0x86, 0x11, 0x28, 0x19, 0xcf,
                                   0xb6, 0x79, 0xe7, 0x09, 0xff, 0xa9, 0x9f, 0x2b, 0xf0, 0xda},
                              895816787.999);
    navigation.ingestSubframe(26, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x50, 0x00, 0x6d,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xf3, 0x5d, 0x1a, 0x5e, 0x00, 0x00, 0x45, 0x22, 0x37, 0xd5},
                              895816775.999);
    navigation.ingestSubframe(26, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x5d, 0x06, 0x8c, 0x27,
                                   0x56, 0x5a, 0x68, 0x52, 0xcc, 0x05, 0x37, 0x09, 0xd1, 0x01,
                                   0x11, 0x0b, 0xd2, 0xa1, 0x0c, 0xdc, 0x00, 0x1a, 0x5e, 0x7e},
                              895816781.999);
    navigation.ingestSubframe(26, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0xff, 0xc7, 0x50, 0x9f,
                                   0x9b, 0x36, 0xff, 0x30, 0x28, 0x77, 0xe6, 0x0e, 0x23, 0xee,
                                   0x26, 0x06, 0x26, 0xaa, 0xff, 0xac, 0x47, 0x5d, 0x08, 0xb3},
                              895816787.999);
    navigation.ingestSubframe(30, {0x8b, 0x07, 0x24, 0x23, 0x26, 0x26, 0x72, 0x51, 0x00, 0x65,
                                   0xe1, 0x6d, 0xa0, 0x32, 0x14, 0xfa, 0x06, 0xcb, 0x90, 0x98,
                                   0xee, 0x35, 0x1a, 0x5e, 0x00, 0x00, 0x10, 0x0a, 0x40, 0x01},
                              895816775.999);
    navigation.ingestSubframe(30, {0x8b, 0x07, 0x24, 0x23, 0x26, 0xab, 0x35, 0xf7, 0xc9, 0x34,
                                   0xee, 0xc6, 0xec, 0x12, 0x47, 0xf9, 0x5f, 0x05, 0x6b, 0x7a,
                                   0xf3, 0x12, 0x45, 0xa1, 0x0d, 0xe3, 0x2e, 0x1a, 0x5e, 0x7d},
                              895816781.999);
    navigation.ingestSubframe(30, {0x8b, 0x07, 0x24, 0x23, 0x27, 0x2e, 0x00, 0x1b, 0xa2, 0x77,
                                   0x8c, 0x27, 0x00, 0x93, 0x26, 0xa6, 0xf4, 0xbc, 0x19, 0xc2,
                                   0x37, 0xe7, 0xcb, 0x95, 0xff, 0xa7, 0x45, 0x35, 0x07, 0x96},
                              895816787.999);
    const std::vector<Observation> observations = {
        {18, 20377568.54608568}, {9, 20471821.411515966},  {12, 20497504.082515426},
        {5, 20130195.087021187}, {30, 21535028.98556908},  {14, 22685867.502919875},
        {15, 23567736.37654278}, {22, 20834684.315369304}, {26, 25148030.973772135}};

    const auto result = navigation.solve(895816788.999, observations);
    ASSERT_TRUE(result);
    EXPECT_GE(result->satellites, 8u);
    EXPECT_LT(result->residualRmsMeters, 3.0);
    EXPECT_FALSE(navigation.solve(895816788.999 + 604800.0, observations));

    PositionFilter filter;
    const auto error = [&](double seconds, const std::vector<Observation>& input) {
        const auto p = navigation.track(filter, seconds, 895816788.999, input);
        if (!p) return 1e9;
        return std::hypot(p->ecefMeters[0] - result->ecefMeters[0],
                          p->ecefMeters[1] - result->ecefMeters[1],
                          p->ecefMeters[2] - result->ecefMeters[2]);
    };
    for (int i = 1; i <= 30; ++i) EXPECT_LT(error(i, observations), 15.0) << i;
    auto faulty = observations;
    faulty[1].pseudorangeMeters += 3000.0;
    for (int i = 31; i <= 40; ++i) EXPECT_LT(error(i, faulty), 15.0) << i;
    const std::vector<Observation> three = {observations[0], observations[4], observations[5]};
    for (int i = 41; i <= 60; ++i) EXPECT_LT(error(i, three), 40.0) << i;
    EXPECT_FALSE(navigation.track(filter, 200.0, 895816788.999, three));
}

TEST(Almanac, SemRecords) {
    constexpr char kSem[] =
        "2  CURRENT.ALM\n 403 233472\n\n"
        "1\n80\n0\n"
        " 2.48098373413086E-03  4.16183471679688E-03 -2.53930920735002E-09\n"
        " 5.15367236328125E+03 -7.17767357826233E-01  5.35387992858887E-02\n"
        "-3.81490945816040E-01  9.72747802734375E-05 -7.27595761418343E-12\n0\n12\n\n"
        "2\n61\n0\n"
        " 1.75042152404785E-02  5.63430786132812E-03 -2.52111931331456E-09\n"
        " 5.15362158203125E+03 -7.69097208976746E-01 -2.04113960266113E-01\n"
        " 1.00000000000000E+00  0.00000000000000E+00  0.00000000000000E+00\n63\n11\n";
    const double toa = 2451 * 604800.0 + 233472.0;
    const auto records = parseSemAlmanac(kSem, toa + 86400.0);
    ASSERT_EQ(records.size(), 2u);
    EXPECT_EQ(records[0].prn, 1);
    EXPECT_DOUBLE_EQ(records[0].toe, toa);
    EXPECT_NEAR(records[0].sqrtA, 5153.672, 1e-3);
    EXPECT_NEAR(records[0].i0, (0.3 + 4.16183471679688e-3) * M_PI, 1e-12);
    EXPECT_EQ(records[0].health, 0);
    EXPECT_EQ(records[1].health, 63);
    EXPECT_TRUE(parseSemAlmanac(kSem, toa + 90 * 86400.0).empty());
    EXPECT_TRUE(parseSemAlmanac("32 X\n403 233472\n1\n", toa).empty());

    const auto look = lookAngles(records[0], toa, geodeticToEcef(0.0, 0.0, 0.0));
    ASSERT_TRUE(look.has_value());
    EXPECT_GE(look->azimuth, 0.0);
    EXPECT_LT(look->azimuth, 2 * M_PI);
    EXPECT_LT(std::abs(look->rangeRate), 1000.0);
}
