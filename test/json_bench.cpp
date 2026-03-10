#include "mlog_define.h"
#include "rapidjson_helper.h"
#include "yyjson_helper.h"
#include "mjson_helper.h"

#include <benchmark/benchmark.h>

#include <string>
#include <iostream>

// static void BM_SplitString_1(benchmark::State& state) {
//     using namespace mff::ep33l;
//     for (auto _ : state) {
//         auto lines = SplitByDot("pilot.odd.acc_to_cp.max_steering_angular_velocity");
//     }
// }
// BENCHMARK(BM_SplitString_1);

// static void BM_SplitString_2(benchmark::State& state) {
//     using namespace mff::ep33l;
//     for (auto _ : state) {
//         auto lines = SplitByDotRegx("pilot.odd.acc_to_cp.max_steering_angular_velocity");
//     }
// }
// BENCHMARK(BM_SplitString_2);

// static void BM_SplitString_3(benchmark::State& state) {
//     using namespace mff::ep33l;
//     for (auto _ : state) {
//         auto lines = SplitByDotSS("pilot.odd.acc_to_cp.max_steering_angular_velocity");
//     }
// }
// BENCHMARK(BM_SplitString_3);

const std::string test_str{
    "{\"curvature_info\" : {\"curv_velocity_limit\" : 34.720000, \"max_curvature\" : 0.001941}, "
    "\"cutin_info\" : [{\"object_id\" : 4537, \"object_type\" : 1}], \"destination_info\" : "
    "{\"distance_to_destination\" : 2352.226900}, \"dis_to_need_merge_point\" : 1000000.000000, "
    "\"fault_diagnosis_info\" : {\"fault_type\" : -1, \"has_fault\" : true}, \"follow_start_info\" "
    ": [{\"is_start\" : true}], \"follow_stop_info\" : [{\"is_stop\" : false}], "
    "\"intersection_info\" : {\"direction\" : 1, \"distance_to_stop_line\" : "
    "1797693134862315708145274237317043567000000000000, \"intersection_length\" : "
    "1797693134862315708145274237317043567000000000000}, \"lane_change_info\" : {\"condition\" : "
    "1, \"confirmation_mode\" : false, \"direction\" : 0, \"status\" : 1, \"trigger_reason\" : 0, "
    "\"type\" : 1}, \"lateral_dodge_info_all\" : [{\"direction\" : -1, \"object_id\" : -10000, "
    "\"object_type\" : -1}], \"leadone_info\" : {\"duration\" : -1.000000, \"object_id\" : 4599, "
    "\"object_type\" : 1, \"time_distance\" : 2.755467}, \"longitudinal_planning_info\" : "
    "{\"velocity_limitation\" : 29.565514}, \"map_matched_info\" : {\"dir_reversed\" : false, "
    "\"lane_count\" : 0, \"lane_id\" : 0, \"lanegroup_count\" : 0, \"match_status\" : 4, "
    "\"road_count\" : 0, \"road_id\" : 22273029328011264, \"tile_id\" : 557039915, \"ur_id\" : "
    "79}, \"merge_split_turn_signal\" : 0, \"mrc_condition_info\" : {\"mrc_execute_type\" : 0, "
    "\"mrc_request_type\" : 0}, \"planning_switch_info\" : {\"cur_planning_switch_state\" : 2, "
    "\"last_planning_switch_state\" : 2, \"switch_need_replan\" : false}, \"ramp_info\" : "
    "{\"distance_to_ramp_end\" : 1797693134862315708145274237317043567000000000000, "
    "\"distance_to_ramp_start\" : 1797693134862315708145274237317043567000000000000}, "
    "\"scene_type\" : {\"type\" : 2}, \"trajectory_info\" : {\"end_point_x\" : -55.758614, "
    "\"polynomial_curve\" : [0.000000, -0.551431, -0.000390, 0.000006, 0.000000, -0.000000], "
    "\"start_point_x\" : 0.000000}, \"virtual_lane_info\" : {\"current_lane_info\" : "
    "{\"lane_point_position\" : [{\"x\" : 2418.858496, \"y\" : -26854.417104, \"z\" : -49.445226}, "
    "{\"x\" : 2417.132630, \"y\" : -26853.430334, \"z\" : -49.445269}, {\"x\" : 2415.406765, \"y\" "
    ": -26852.443565, \"z\" : -49.445312}, {\"x\" : 2413.680899, \"y\" : -26851.456795, \"z\" : "
    "-49.445355}, {\"x\" : 2412.230031, \"y\" : -26850.639684, \"z\" : -49.445393}, {\"x\" : "
    "2410.779164, \"y\" : -26849.822573, \"z\" : -49.445430}, {\"x\" : 2409.328296, \"y\" : "
    "-26849.005461, \"z\" : -49.445468}, {\"x\" : 2407.806594, \"y\" : -26848.148501, \"z\" : "
    "-49.445509}, {\"x\" : 2406.284893, \"y\" : -26847.291540, \"z\" : -49.445550}, {\"x\" : "
    "2404.763191, \"y\" : -26846.434580, \"z\" : -49.445591}, {\"x\" : 2403.241490, \"y\" : "
    "-26845.577619, \"z\" : -49.445632}, {\"x\" : 2401.506369, \"y\" : -26844.596017, \"z\" : "
    "-49.445681}, {\"x\" : 2399.771249, \"y\" : -26843.614416, \"z\" : -49.445731}, {\"x\" : "
    "2398.036128, \"y\" : -26842.632814, \"z\" : -49.445780}, {\"x\" : 2396.301008, \"y\" : "
    "-26841.651212, \"z\" : -49.445830}, {\"x\" : 2394.565887, \"y\" : -26840.669611, \"z\" : "
    "-49.445879}, {\"x\" : 2393.007606, \"y\" : -26839.787673, \"z\" : -49.445926}, {\"x\" : "
    "2391.449324, \"y\" : -26838.905735, \"z\" : -49.445973}, {\"x\" : 2389.891043, \"y\" : "
    "-26838.023797, \"z\" : -49.446020}, {\"x\" : 2388.332762, \"y\" : -26837.141859, \"z\" : "
    "-49.446068}, {\"x\" : 2386.774480, \"y\" : -26836.259921, \"z\" : -49.446115}, {\"x\" : "
    "2385.323614, \"y\" : -26835.442804, \"z\" : -49.446160}, {\"x\" : 2383.872747, \"y\" : "
    "-26834.625688, \"z\" : -49.446206}, {\"x\" : 2382.421881, \"y\" : -26833.808572, \"z\" : "
    "-49.446252}, {\"x\" : 2380.685386, \"y\" : -26832.819324, \"z\" : -49.446308}, {\"x\" : "
    "2378.948892, \"y\" : -26831.830077, \"z\" : -49.446364}, {\"x\" : 2377.214689, \"y\" : "
    "-26830.853564, \"z\" : -49.446421}, {\"x\" : 2375.480486, \"y\" : -26829.877052, \"z\" : "
    "-49.446479}, {\"x\" : 2373.746284, \"y\" : -26828.900540, \"z\" : -49.446536}, {\"x\" : "
    "2372.091213, \"y\" : -26827.962381, \"z\" : -49.446595}, {\"x\" : 2370.436142, \"y\" : "
    "-26827.024222, \"z\" : -49.446654}, {\"x\" : 2368.781071, \"y\" : -26826.086063, \"z\" : "
    "-49.446713}, {\"x\" : 2367.126000, \"y\" : -26825.147903, \"z\" : -49.446772}, {\"x\" : "
    "2365.470929, \"y\" : -26824.209744, \"z\" : -49.446831}, {\"x\" : 2363.815858, \"y\" : "
    "-26823.271585, \"z\" : -49.446890}, {\"x\" : 2362.160788, \"y\" : -26822.333426, \"z\" : "
    "-49.446949}, {\"x\" : 2360.505716, \"y\" : -26821.395267, \"z\" : -49.447008}, {\"x\" : "
    "2358.850646, \"y\" : -26820.457108, \"z\" : -49.447067}, {\"x\" : 2357.195574, \"y\" : "
    "-26819.518949, \"z\" : -49.447126}, {\"x\" : 2355.540504, \"y\" : -26818.580790, \"z\" : "
    "-49.447185}, {\"x\" : 2353.805539, \"y\" : -26817.600026, \"z\" : -49.447252}, {\"x\" : "
    "2352.070573, \"y\" : -26816.619262, \"z\" : -49.447319}, {\"x\" : 2350.335608, \"y\" : "
    "-26815.638499, \"z\" : -49.447386}, {\"x\" : 2348.600643, \"y\" : -26814.657735, \"z\" : "
    "-49.447453}, {\"x\" : 2346.865678, \"y\" : -26813.676972, \"z\" : -49.447520}, {\"x\" : "
    "2345.130713, \"y\" : -26812.696208, \"z\" : -49.447587}, {\"x\" : 2343.566514, \"y\" : "
    "-26811.815326, \"z\" : -49.447650}, {\"x\" : 2342.002315, \"y\" : -26810.934443, \"z\" : "
    "-49.447713}, {\"x\" : 2340.438115, \"y\" : -26810.053560, \"z\" : -49.447776}, {\"x\" : "
    "2338.873916, \"y\" : -26809.172677, \"z\" : -49.447840}, {\"x\" : 2337.309717, \"y\" : "
    "-26808.291794, \"z\" : -49.447903}, {\"x\" : 2335.744602, \"y\" : -26807.405816, \"z\" : "
    "-49.447969}, {\"x\" : 2334.179486, \"y\" : -26806.519837, \"z\" : -49.448035}, {\"x\" : "
    "2332.614370, \"y\" : -26805.633858, \"z\" : -49.448100}, {\"x\" : 2331.049255, \"y\" : "
    "-26804.747879, \"z\" : -49.448166}, {\"x\" : 2329.484140, \"y\" : -26803.861900, \"z\" : "
    "-49.448232}, {\"x\" : 2327.749367, \"y\" : -26802.882192, \"z\" : -49.448309}, {\"x\" : "
    "2326.014594, \"y\" : -26801.902483, \"z\" : -49.448386}, {\"x\" : 2324.279821, \"y\" : "
    "-26800.922775, \"z\" : -49.448463}, {\"x\" : 2322.545048, \"y\" : -26799.943067, \"z\" : "
    "-49.448540}, {\"x\" : 2320.810275, \"y\" : -26798.963358, \"z\" : -49.448617}, {\"x\" : "
    "2319.075503, \"y\" : -26797.983650, \"z\" : -49.448694}, {\"x\" : 2317.340730, \"y\" : "
    "-26797.003941, \"z\" : -49.448770}, {\"x\" : 2315.605957, \"y\" : -26796.024233, \"z\" : "
    "-49.448847}, {\"x\" : 2313.936791, \"y\" : -26795.082529, \"z\" : -49.448927}, {\"x\" : "
    "2312.267624, \"y\" : -26794.140825, \"z\" : -49.449008}, {\"x\" : 2310.598458, \"y\" : "
    "-26793.199121, \"z\" : -49.449088}, {\"x\" : 2308.929291, \"y\" : -26792.257417, \"z\" : "
    "-49.449168}, {\"x\" : 2307.260125, \"y\" : -26791.315714, \"z\" : -49.449248}, {\"x\" : "
    "2305.590959, \"y\" : -26790.374010, \"z\" : -49.449328}, {\"x\" : 2303.921792, \"y\" : "
    "-26789.432305, \"z\" : -49.449408}, {\"x\" : 2302.252626, \"y\" : -26788.490601, \"z\" : "
    "-49.449488}, {\"x\" : 2300.583459, \"y\" : -26787.548898, \"z\" : -49.449568}, {\"x\" : "
    "2298.914293, \"y\" : -26786.607194, \"z\" : -49.449649}, {\"x\" : 2297.245127, \"y\" : "
    "-26785.665490, \"z\" : -49.449729}, {\"x\" : 2295.575960, \"y\" : -26784.723786, \"z\" : "
    "-49.449809}, {\"x\" : 2293.906794, \"y\" : -26783.782083, \"z\" : -49.449889}, {\"x\" : "
    "2292.455932, \"y\" : -26782.964949, \"z\" : -49.449962}, {\"x\" : 2291.005069, \"y\" : "
    "-26782.147815, \"z\" : -49.450036}, {\"x\" : 2289.554207, \"y\" : -26781.330681, \"z\" : "
    "-49.450110}, {\"x\" : 2288.039911, \"y\" : -26780.472365, \"z\" : -49.450188}, {\"x\" : "
    "2286.525614, \"y\" : -26779.614050, \"z\" : -49.450266}, {\"x\" : 2285.011318, \"y\" : "
    "-26778.755734, \"z\" : -49.450345}, {\"x\" : 2283.497022, \"y\" : -26777.897418, \"z\" : "
    "-49.450423}, {\"x\" : 2281.757127, \"y\" : -26776.917526, \"z\" : -49.450516}, {\"x\" : "
    "2280.017232, \"y\" : -26775.937634, \"z\" : -49.450610}, {\"x\" : 2278.277337, \"y\" : "
    "-26774.957742, \"z\" : -49.450703}, {\"x\" : 2276.537442, \"y\" : -26773.977850, \"z\" : "
    "-49.450796}, {\"x\" : 2274.797548, \"y\" : -26772.997958, \"z\" : -49.450889}, {\"x\" : "
    "2273.057652, \"y\" : -26772.018066, \"z\" : -49.450982}, {\"x\" : 2271.498460, \"y\" : "
    "-26771.131009, \"z\" : -49.451068}, {\"x\" : 2269.939267, \"y\" : -26770.243952, \"z\" : "
    "-49.451155}, {\"x\" : 2268.380075, \"y\" : -26769.356894, \"z\" : -49.451241}, {\"x\" : "
    "2266.820882, \"y\" : -26768.469837, \"z\" : -49.451328}, {\"x\" : 2265.261690, \"y\" : "
    "-26767.582780, \"z\" : -49.451414}, {\"x\" : 2263.527035, \"y\" : -26766.603694, \"z\" : "
    "-49.451515}, {\"x\" : 2261.792381, \"y\" : -26765.624607, \"z\" : -49.451615}, {\"x\" : "
    "2260.057726, \"y\" : -26764.645521, \"z\" : -49.451716}, {\"x\" : 2258.323071, \"y\" : "
    "-26763.666434, \"z\" : -49.451816}, {\"x\" : 2256.588416, \"y\" : -26762.687348, \"z\" : "
    "-49.451917}, {\"x\" : 2254.853761, \"y\" : -26761.708261, \"z\" : -49.452018}, {\"x\" : "
    "2253.119107, \"y\" : -26760.729175, \"z\" : -49.452118}, {\"x\" : 2251.384452, \"y\" : "
    "-26759.750088, \"z\" : -49.452219}, {\"x\" : 2249.649798, \"y\" : -26758.771002, \"z\" : "
    "-49.452319}, {\"x\" : 2247.915141, \"y\" : -26757.791916, \"z\" : -49.452420}, {\"x\" : "
    "2246.265488, \"y\" : -26756.860645, \"z\" : -49.452521}, {\"x\" : 2244.615835, \"y\" : "
    "-26755.929375, \"z\" : -49.452623}, {\"x\" : 2242.966181, \"y\" : -26754.998104, \"z\" : "
    "-49.452724}, {\"x\" : 2241.316528, \"y\" : -26754.066834, \"z\" : -49.452826}, {\"x\" : "
    "2239.666875, \"y\" : -26753.135564, \"z\" : -49.452927}, {\"x\" : 2238.017221, \"y\" : "
    "-26752.204293, \"z\" : -49.453029}, {\"x\" : 2236.367568, \"y\" : -26751.273023, \"z\" : "
    "-49.453130}, {\"x\" : 2234.717915, \"y\" : -26750.341752, \"z\" : -49.453232}, {\"x\" : "
    "2233.068262, \"y\" : -26749.410482, \"z\" : -49.453333}, {\"x\" : 2231.418607, \"y\" : "
    "-26748.479211, \"z\" : -49.453434}, {\"x\" : 2229.683495, \"y\" : -26747.497571, \"z\" : "
    "-49.453546}, {\"x\" : 2227.948384, \"y\" : -26746.515931, \"z\" : -49.453657}, {\"x\" : "
    "2226.213272, \"y\" : -26745.534290, \"z\" : -49.453768}, {\"x\" : 2224.478160, \"y\" : "
    "-26744.552650, \"z\" : -49.453880}, {\"x\" : 2222.743049, \"y\" : -26743.571010, \"z\" : "
    "-49.453991}, {\"x\" : 2221.149758, \"y\" : -26742.669916, \"z\" : -49.454096}, {\"x\" : "
    "2219.556467, \"y\" : -26741.768823, \"z\" : -49.454201}, {\"x\" : 2217.963176, \"y\" : "
    "-26740.867730, \"z\" : -49.454306}, {\"x\" : 2216.369885, \"y\" : -26739.966637, \"z\" : "
    "-49.454412}, {\"x\" : 2214.776594, \"y\" : -26739.065544, \"z\" : -49.454517}, {\"x\" : "
    "2213.183303, \"y\" : -26738.164450, \"z\" : -49.454622}, {\"x\" : 2211.574113, \"y\" : "
    "-26737.251815, \"z\" : -49.454732}, {\"x\" : 2209.964922, \"y\" : -26736.339179, \"z\" : "
    "-49.454842}, {\"x\" : 2208.355731, \"y\" : -26735.426544, \"z\" : -49.454951}, {\"x\" : "
    "2206.746540, \"y\" : -26734.513908, \"z\" : -49.455061}, {\"x\" : 2205.137349, \"y\" : "
    "-26733.601273, \"z\" : -49.455171}, {\"x\" : 2203.528159, \"y\" : -26732.688637, \"z\" : "
    "-49.455281}, {\"x\" : 2201.918967, \"y\" : -26731.776002, \"z\" : -49.455390}, {\"x\" : "
    "2200.180976, \"y\" : -26730.797210, \"z\" : -49.455514}, {\"x\" : 2198.442984, \"y\" : "
    "-26729.818418, \"z\" : -49.455637}, {\"x\" : 2196.704992, \"y\" : -26728.839626, \"z\" : "
    "-49.455760}, {\"x\" : 2194.967001, \"y\" : -26727.860835, \"z\" : -49.455883}, {\"x\" : "
    "2193.229009, \"y\" : -26726.882043, \"z\" : -49.456007}, {\"x\" : 2191.491017, \"y\" : "
    "-26725.903251, \"z\" : -49.456130}, {\"x\" : 2189.753026, \"y\" : -26724.924459, \"z\" : "
    "-49.456253}, {\"x\" : 2188.015034, \"y\" : -26723.945667, \"z\" : -49.456376}, {\"x\" : "
    "2186.277043, \"y\" : -26722.966876, \"z\" : -49.456499}, {\"x\" : 2184.542850, \"y\" : "
    "-26721.990320, \"z\" : -49.456626}, {\"x\" : 2182.808657, \"y\" : -26721.013765, \"z\" : "
    "-49.456753}, {\"x\" : 2181.074465, \"y\" : -26720.037209, \"z\" : -49.456879}, {\"x\" : "
    "2179.340272, \"y\" : -26719.060653, \"z\" : -49.457008}, {\"x\" : 2177.606079, \"y\" : "
    "-26718.084096, \"z\" : -49.457136}, {\"x\" : 2176.736692, \"y\" : -26717.583081, \"z\" : "
    "-49.457201}, {\"x\" : 2175.867304, \"y\" : -26717.082066, \"z\" : -49.457266}, {\"x\" : "
    "2174.997916, \"y\" : -26716.581051, \"z\" : -49.457332}, {\"x\" : 2174.128528, \"y\" : "
    "-26716.080036, \"z\" : -49.457397}, {\"x\" : 2172.394336, \"y\" : -26715.103477, \"z\" : "
    "-49.457528}, {\"x\" : 2170.660144, \"y\" : -26714.126919, \"z\" : -49.457660}, {\"x\" : "
    "2168.925951, \"y\" : -26713.150360, \"z\" : -49.457791}, {\"x\" : 2167.191760, \"y\" : "
    "-26712.173802, \"z\" : -49.457923}, {\"x\" : 2165.627569, \"y\" : -26711.292883, \"z\" : "
    "-49.458043}, {\"x\" : 2164.063378, \"y\" : -26710.411964, \"z\" : -49.458164}, {\"x\" : "
    "2162.499186, \"y\" : -26709.531045, \"z\" : -49.458285}, {\"x\" : 2160.934996, \"y\" : "
    "-26708.650126, \"z\" : -49.458406}, {\"x\" : 2159.370805, \"y\" : -26707.769208, \"z\" : "
    "-49.458527}, {\"x\" : 2157.812534, \"y\" : -26706.887222, \"z\" : -49.458650}, {\"x\" : "
    "2156.254263, \"y\" : -26706.005236, \"z\" : -49.458773}, {\"x\" : 2154.695993, \"y\" : "
    "-26705.123251, \"z\" : -49.458896}, {\"x\" : 2153.137722, \"y\" : -26704.241265, \"z\" : "
    "-49.459019}, {\"x\" : 2151.579452, \"y\" : -26703.359280, \"z\" : -49.459142}, {\"x\" : "
    "2149.929345, \"y\" : -26702.425441, \"z\" : -49.459277}, {\"x\" : 2148.279238, \"y\" : "
    "-26701.491603, \"z\" : -49.459411}, {\"x\" : 2146.629131, \"y\" : -26700.557764, \"z\" : "
    "-49.459546}, {\"x\" : 2144.979024, \"y\" : -26699.623926, \"z\" : -49.459680}, {\"x\" : "
    "2143.328917, \"y\" : -26698.690088, \"z\" : -49.459815}, {\"x\" : 2141.678810, \"y\" : "
    "-26697.756249, \"z\" : -49.459949}, {\"x\" : 2140.028703, \"y\" : -26696.822411, \"z\" : "
    "-49.460084}, {\"x\" : 2138.378596, \"y\" : -26695.888572, \"z\" : -49.460218}, {\"x\" : "
    "2136.728489, \"y\" : -26694.954734, \"z\" : -49.460353}, {\"x\" : 2135.078381, \"y\" : "
    "-26694.020896, \"z\" : -49.460487}, {\"x\" : 2134.198777, \"y\" : -26693.548012, \"z\" : "
    "-49.460560}, {\"x\" : 2132.467142, \"y\" : -26692.564410, \"z\" : -49.460707}, {\"x\" : "
    "2130.735506, \"y\" : -26691.580808, \"z\" : -49.460854}, {\"x\" : 2129.003870, \"y\" : "
    "-26690.597206, \"z\" : -49.461001}, {\"x\" : 2127.272235, \"y\" : -26689.613604, \"z\" : "
    "-49.461148}, {\"x\" : 2125.540599, \"y\" : -26688.630001, \"z\" : -49.461295}, {\"x\" : "
    "2123.808963, \"y\" : -26687.646399, \"z\" : -49.461442}, {\"x\" : 2122.077327, \"y\" : "
    "-26686.662797, \"z\" : -49.461589}, {\"x\" : 2120.345692, \"y\" : -26685.679195, \"z\" : "
    "-49.461736}, {\"x\" : 2118.610356, \"y\" : -26684.696256, \"z\" : -49.461887}, {\"x\" : "
    "2116.875021, \"y\" : -26683.713317, \"z\" : -49.462038}, {\"x\" : 2115.139686, \"y\" : "
    "-26682.730378, \"z\" : -49.462189}], \"lc_map_decision\" : 0, \"lc_map_decision_offset\" : "
    "340282346638528859811704183484516925439.000000}}}"};

const std::string cm_str {
    "{\"CheckNodesHealth\" : 1, \"ELKFeedDebounce\": -1, \"Is2V1RSensorSetOK\" : -1, "
    "\"Is7V5RSensorSetOK\" : 1, \"IsABSActive\" :-1, \"IsACCActive\" : 0, \"IsACCFunctionOK\" : 0, "
    "\"IsACCReady\" : -1, \"IsAEBActive\": 0, \"IsAPAActive\" : 0, \"IsAPACancelFromFicm\" : 1, "
    "\"IsAPACancelFromPause\": -1, \"IsAPADriveModeSupported\" : 1, \"IsAPAMdCheckOK\" : 1, "
    "\"IsAPAParkinFromFicm\": 0, \"IsAPAParkinFromRemote\" : 0, \"IsAPAParkingActive\" : 0, "
    "\"IsAPAParkoutFromFicm\": -1, \"IsAPAParkoutFromRemote\" : -1, \"IsAPAPauseOverCount\" : -1, "
    "\"IsAPAPauseOvertime\": -1, \"IsAPAPlanningCompleteFail\" : -1, \"IsAPAPlanningCompleteOk\" : "
    "0, \"IsAPAPlanningOk\" : -1, \"IsAPAPlanningRunning\" : -1, \"IsAPAResumeFromFicm\" :-1, "
    "\"IsAPASearchingInFromIpk\" : 0, \"IsAPASlopeOverLimit\" : 0, \"IsApaSpeedHigh\": 0, "
    "\"IsAPASteeringOverride\" : -1, \"IsAbnormalLane\" : 0, \"IsAbnormalWidth\": 0, "
    "\"IsAccelerationIntervened\" : -1, \"IsActivationSpeedWithinThreshold\" :1, "
    "\"IsActiveSafetyFunctionsOff\" : 1, \"IsActuatorACCWorking\" : 1, \"IsActuatorCPWorking\": 1, "
    "\"IsAroundViewSwitchOn\" : 1, \"IsAutoDriveEnabled\" : -1, \"IsAutoDriveReady\": 0, "
    "\"IsAvailableRouteExist\" : 1, \"IsBackSlide\" : 0, \"IsBackward\" : "
    "-1,\"IsBluetoothConnectSuccess\" : 0, \"IsBrakeOverride\" : -1, \"IsBrakingApplied\": -1, "
    "\"IsCameraInitOK\" : -1, \"IsCarAheadAndBehind\" : -1, \"IsChangingLane\": -1, "
    "\"IsChargerUnplugged\" : 1, \"IsCommandExecutedOK\" : 1, \"IsConfigEnableApaIn\": 1, "
    "\"IsConfigEnableApaOut\" : 1, \"IsConfigEnableLpnp\" : -1, \"IsCrossingLane\": 0, "
    "\"IsCurrentInACCActiveState\" : 0, \"IsCurrentInAPAActiveState\" : 0, \"IsCurrentInAPAState\" "
    ": 0, \"IsCurrentInActiveState\" : 0, \"IsCurrentInHNPActiveState\": 0, "
    "\"IsCurrentInLPNPActiveState\" : 0, \"IsCurrentInMappingActiveState\" : "
    "0,\"IsCurrentInPilotActiveState\" : 0, \"IsCurrentInRADSActiveState\" : 0, "
    "\"IsDestinationWithinThreshold\": 0, \"IsDoorClosed\" : 1, \"IsDoorClosedNew\" : 1, "
    "\"IsDoorStatusOK\" : -1, \"IsDriveModeOk\" : 1, \"IsDriverAndPassengerDoorOpened\" : 0, "
    "\"IsDriverBeltOk\": 1, \"IsDriverBraking\" : 1, \"IsDriverGetOff\" : -1, \"IsDriverOvertake\" "
    ":-1, \"IsDriverPresent\" : -1, \"IsDriverSteeringTorqueWithinThreshold\" : -1,\"IsELKActive\" "
    ": -1, \"IsELKActiveToPassive\" : -1, \"IsELKChangeLane\" : -1,\"IsELKCurvatureOK\" : -1, "
    "\"IsELKDriveBrakeApplied\" : -1, \"IsELKDriveSteeringOK\": -1, \"IsELKHandsOn\" : -1, "
    "\"IsELKLaneWidthOK\" : -1, \"IsELKPassiveToStandby\": -1, \"IsELKSpeedRangeOK\" : -1, "
    "\"IsELKStandby\" : -1, \"IsELKSteerRateOK\": -1, \"IsELKSwitchOK\" : -1, \"IsELKYawRateOK\" : "
    "-1, \"IsEPBApplied\" : 0, \"IsESCActive\" : -1, \"IsEnableAutoDriveReady\" : 1, "
    "\"IsEnteringParkingLotFromHut\": 0, \"IsEnteringParkingLotSpeedIsValid\" : -1, "
    "\"IsErrorCHappen\" : -1, \"IsEspSwOn\": 1, \"IsLExecutorECUOK\" : 1, "
    "\"IsExecutorShakeHandsOFF\" : -1, \"IsExecutorShakeHandsOK\": -1, \"IsFctbRctbActive\" : -1, "
    "\"IsFrontCameraNormal\" : -1, \"IsFrontRadarNormal\": -1, \"IsFrontWiperOK\" : -1, "
    "\"IsFunctionActive\" : -1, \"IsGearDriveApplied\": 0, \"IsGearIntervened\" : -1, "
    "\"IsGearParkApplied\" : 0, \"IsGearReverseApplied\": 1, \"IsGeneralConditionOK\" : -1, "
    "\"IsHDMapCheckOK\" : -1, \"IsStateHnpActive\" :0, \"IsHNPFunctionOK\" : 0, "
    "\"IsHNPIsCancelledByHut\" : -1, \"IsHNPReady\" : -1,\"IsHODErrorNeedToWarn\" : -1, "
    "\"IsHODStatusOK\" : -1, \"IsHarzardWarningLightsOn\": -1, \"IsHoodClosed\" : 1, "
    "\"IsHoodDoorOpened\" : 0, \"IsHutInParkingMainInterface\": -1, \"IsHutMainScreenInterface\" : "
    "-1, \"IsIBSStatusOK\" : -1, \"IsIndicatorLampOn\": -1, \"IsLDWPEnabled\" : -1, "
    "\"IsLDWPHandsOn\" : -1, \"IsLDWPReady\" : -1, \"IsLDWPSwitchedOn\" : -1, \"IsLKAIBSStatusOK\" "
    ": -1, \"IsLPNPActive\" : 0, \"IsLPNPCanRetainCruising\": -1, \"IsLPNPCanRetainMapping\" : -1, "
    "\"IsLPNPCruisingCanBeActivated\" : -1,\"IsLPNPCruisingComplete\" : -1, "
    "\"IsLPNPCruisingOverSpeed\" : -1, \"IsLPNPDriveModeAvailable\": -1, \"IsLPNPFunctionOK\" : 0, "
    "\"IsLPNPInGuideLearn\" : 0, \"IsLPNPMappingActive\": -1, \"IsLPNPMappingCanBeActivated\" : "
    "-1, \"IsLPNPMappingCompleteFailed\" :-1, \"IsLPNPMappingCompleteSuccessed\" : -1, "
    "\"IsLPNPMappingOverDistance\" : -1,\"IsLPNPMappingOverSpeed\" : -1, "
    "\"IsLPNPMappingSpeedOver15\" : -1, \"IsLPNPOverRampPercent\": -1, \"IsLPNPParkin\" : 0, "
    "\"IsLPNPPhaseOK\" : 0, \"IsLaneBoundaryMissing\" :1, \"IsLaneBoundaryValid\" : -1, "
    "\"IsLaneChangePointMissed\" : -1, \"IsLaneChangeSpeedWithinThreshold\": -1, "
    "\"IsLaneCurvatureValid\" : -1, \"IsLaneWidthValid\" : -1, \"IsLocalizationOnMap\": 0, "
    "\"IsMDCStatusOK\" : -1, \"IsMDCommandOK\" : -1, \"IsMDDiagEnterMRCRequired\": -1, "
    "\"IsMPilotConflicted\" : -1, \"IsMPilotQuitDueToSpeedRange\" : -1, \"IsMPilotSwitchedOn\": 1, "
    "\"IsMapOddWithinThreshold\" : 0, \"IsMappingActive\" : 0, \"IsMpilotQuitDueToBom\": -1, "
    "\"IsMpilotQuitDueToBrakePedalPressed\" : -1, \"IsMpilotQuitDueToDoorOpen\": -1, "
    "\"IsMpilotQuitDueToImuData\" : -1, \"IsPNPPlanningCompleteFail\" : 0, "
    "\"IsNPPlanningCompleteOk\" : 0, \"IsHNPPlanningDiagInfoFault\" : 1, \"IsNPPlanningReady\": 1, "
    "\"IsNPPlanningStoppingCompleteOk\" : -1, \"IsNavigationOn\" : 1, "
    "\"IsNonAPFunctionActivated\": 0, \"IsObstacleAheadOvertime\" : -1, \"IsOcStandby\" : -1, "
    "\"IsOffCmdRecived\": -1, \"IsOnRoute\" : 0, \"IsOtStandby\" : -1, "
    "\"IsOtherConditionConflicted\": -1, \"IsOverridden\" : -1, \"IsParkOutDirectionExist\" : -1, "
    "\"IsParkOvertime\": 1, \"IsParkingSlotUsable\" : 0, \"IsPauseOvertime\" : -1, "
    "\"IsPilotActive\": 0, \"IsPilotFunctionOK\" : 0, \"IsPilotReady\" : -1, "
    "\"IsPilotSteeringIntervened\": -1, \"IsPlanningSwitchReady\" : -1, \"IsPowerModeOn\" : 1, "
    "\"IsPreActive\" :0, \"IsQuitCmdRecived\" : -1, \"IsRADSControlUnitError\" : 0, "
    "\"IsRADSDetectedObstacles\": 0, \"IsRADSDriveModeAvailable\" : 1, \"IsRADSFuncActiveTimeout\" "
    ": 0, \"IsRADSFuncEnabled\": 1, \"IsRADSFuncShouldExit\" : 0, \"IsRADSGearInterfered\" : 0, "
    "\"IsRADSSlopeTooHigh\": 0, \"IsRADSSuspendTimesExceed\" : -1, \"IsRADSSystemError\" : 0, "
    "\"IsRPAFinishFromApp\": -1, \"IsReStandby\" : -1, \"IsRelativeDegreeOverLimit\" : 0, "
    "\"IsRoadGradeConformsParkingLot\": -1, \"IsRoadTypeConformsParkingLot\" : -1, "
    "\"IsRoutingComplete\" : 1, \"IsSpeedValid\": -1, \"IsStandbyCmdReceived\" : -1, "
    "\"IsStandbyDoubleCheckOK\" : -1, \"IsStandstillWait\": -1, \"IsStateForbiddenActive\" : -1, "
    "\"IsStateMRMActive\" : -1, \"IsSteeringAngleWithinThreshold\": 0, \"IsSteeringIntervened\" : "
    "-1, \"IsSteeringOverride\" : 0, \"IsSteeringWheelAngularSpeedOK\": -1, "
    "\"IsSuggestedSlotExist\" : 0, \"IsSurrCameraAndUSSOK\" : 1, \"IsSystemFalling\": -1, "
    "\"IsTCSActive\" : -1, \"IsTakeOverNeeded\" : -1, \"IsThrottleOverride\": 0, "
    "\"IsTrajectoryNeeded\" : 1, \"IsTrunkClosed\" : 1, \"IsTrunkDoorOpened\": 0, \"IsTurnLeft\" : "
    "-1, \"IsTurnRight\" : -1, \"IsUnderGround\" : 1, \"IsUserChooseLPNPAutoPush\": -1, "
    "\"IsUserChooseLPNPBackActive\" : -1, \"IsUserChooseOutDirection\" : "
    "-1,\"IsUserChooseTargetSlot\" : 0, \"IsVehicleInNapMode\" : 0, \"IsVehicleMoved\": -1, "
    "\"IsVehicleNearTheBourn\" : 0, \"IsVehicleSpeedTooHigh\" : 0, \"IsVehicleStationary\": 1, "
    "\"IsVehicleStationaryTimeout\" : 0, \"IsYawRateValid\" : -1, \"PreActiveCmdSendSuccess\": -1, "
    "\"PreActiveEnableAutoSuccess\" : -1, \"PreActiveSetCSTDSuccess\" : -1, "
    "\"PreActiveSetFunctionModeSuccess\" : -1, \"PreActiveSetPlanningModeSuccess\" : "
    "-1,\"PreActiveSetStandstillSuccess\" : -1, \"TooManyParkingTimes\" : 0, "
    "\"__trans-ActivateButtonDebounceRoot-ActivateButtonLongPress-ActivateButtonOff-1-LongPressto "
    "Off\" : -1, "
    "\"__trans-ActivateButtonDebounceRoot-ActivateButtonOff-ActivateButtonPrePress-1-Offto "
    "PrePress\" : 0, "
    "\"__trans-ActivateButtonDebounceRoot-ActivateButtonPrePress-ActivateButtonOff-1-PrePressto "
    "Off\" : -1, "
    "\"__trans-ActivateButtonDebounceRoot-ActivateButtonPrePress-ActivateButtonPress-1-PrePressto "
    "Press\" : -1, "
    "\"__trans-ActivateButtonDebounceRoot-ActivateButtonPress-ActivateButtonLongPress-1-Pressto "
    "LongPress\" : -1, "
    "\"__trans-ActivateButtonDebounceRoot-ActivateButtonPress-ActivateButtonOff-1-Pressto Off\" : "
    "-1, "
    "\"__trans-ActivateButtonLongPress-ActivateButtonLongPress-ActivateButtonLongPress-1-"
    "LongPressFeature\" : -1, "
    "\"__trans-ActivateButtonOff-ActivateButtonOff-ActivateButtonOff-1-OffFeature\" : 0, "
    "\"__trans-BtnCancelDebounceRoot-BtnCancelLongPress-BtnCancelOff-1-LongPressto Off\" : -1, "
    "\"__trans-BtnCancelDebounceRoot-BtnCancelOff-BtnCancelPrePress-1-Offto PrePress\" : 0, "
    "\"__trans-BtnCancelDebounceRoot-BtnCancelPrePress-BtnCancelOff-1-PrePressto Off\" : -1, "
    "\"__trans-BtnCancelDebounceRoot-BtnCancelPrePress-BtnCancelPress-1-PrePressto Press\" : -1, "
    "\"__trans-BtnCancelDebounceRoot-BtnCancelPress-BtnCancelLongPress-1-Pressto LongPress\" : -1, "
    "\"__trans-BtnCancelDebounceRoot-BtnCancelPress-BtnCancelOff-1-Pressto Off\" : -1, "
    "\"__trans-BtnCancelLongPress-BtnCancelLongPress-BtnCancelLongPress-1-LongPressFeature\" : -1, "
    "\"__trans-BtnCancelOff-BtnCancelOff-BtnCancelOff-1-Off Feature\": 0, "
    "\"__trans-BtnHeadwayDecDebounceRoot-BtnHeadwayDecLongPress-BtnHeadwayDecOff-1-LongPressto "
    "Off\" : -1, "
    "\"__trans-BtnHeadwayDecDebounceRoot-BtnHeadwayDecOff-BtnHeadwayDecPrePress-1-Offto PrePress\" "
    ": 0, \"__trans-BtnHeadwayDecDebounceRoot-BtnHeadwayDecPrePress-BtnHeadwayDecOff-1-PrePressto "
    "Off\" : -1, "
    "\"__trans-BtnHeadwayDecDebounceRoot-BtnHeadwayDecPrePress-BtnHeadwayDecPress-1-PrePressto "
    "Press\" : -1, "
    "\"__trans-BtnHeadwayDecDebounceRoot-BtnHeadwayDecPress-BtnHeadwayDecLongPress-1-Pressto "
    "LongPress\" : -1, "
    "\"__trans-BtnHeadwayDecDebounceRoot-BtnHeadwayDecPress-BtnHeadwayDecOff-1-Pressto Off\" : -1, "
    "\"__trans-BtnHeadwayDecLongPress-BtnHeadwayDecLongPress-BtnHeadwayDecLongPress-1-"
    "LongPressFeature\" : -1, "
    "\"__trans-BtnHeadwayDecOff-BtnHeadwayDecOff-BtnHeadwayDecOff-1-OffFeature\" : 0, "
    "\"__trans-BtnHeadwayIncDebounceRoot-BtnHeadwayIncLongPress-BtnHeadwayIncOff-1-LongPressto "
    "Off\" : -1, "
    "\"__trans-BtnHeadwayIncDebounceRoot-BtnHeadwayIncOff-BtnHeadwayIncPrePress-1-Offto PrePress\" "
    ": 0, \"__trans-BtnHeadwayIncDebounceRoot-BtnHeadwayIncPrePress-BtnHeadwayIncOff-1-PrePressto "
    "Off\" : -1, "
    "\"__trans-BtnHeadwayIncDebounceRoot-BtnHeadwayIncPrePress-BtnHeadwayIncPress-1-PrePressto "
    "Press\" : -1, "
    "\"__trans-BtnHeadwayIncDebounceRoot-BtnHeadwayIncPress-BtnHeadwayIncLongPress-1-Pressto "
    "LongPress\" : -1, "
    "\"__trans-BtnHeadwayIncDebounceRoot-BtnHeadwayIncPress-BtnHeadwayIncOff-1-Pressto Off\" : -1, "
    "\"__trans-BtnHeadwayIncLongPress-BtnHeadwayIncLongPress-BtnHeadwayIncLongPress-1-"
    "LongPressFeature\" : -1, "
    "\"__trans-BtnHeadwayIncOff-BtnHeadwayIncOff-BtnHeadwayIncOff-1-OffFeature\" : 0, "
    "\"__trans-BtnSetDebounceRoot-BtnSetLongPress-BtnSetOff-1-LongPressto Off\" : -1, "
    "\"__trans-BtnSetDebounceRoot-BtnSetOff-BtnSetPrePress-1-Off toPrePress\" : 0, "
    "\"__trans-BtnSetDebounceRoot-BtnSetPrePress-BtnSetOff-1-PrePressto Off\" : -1, "
    "\"__trans-BtnSetDebounceRoot-BtnSetPrePress-BtnSetPress-1-PrePressto Press\" : -1, "
    "\"__trans-BtnSetDebounceRoot-BtnSetPress-BtnSetLongPress-1-Pressto LongPress\" : -1, "
    "\"__trans-BtnSetDebounceRoot-BtnSetPress-BtnSetOff-1-Pressto Off\" : -1, "
    "\"__trans-BtnSetLongPress-BtnSetLongPress-BtnSetLongPress-1-LongPressFeature\" : -1, "
    "\"__trans-BtnSetOff-BtnSetOff-BtnSetOff-1-Off Feature\" : 0, "
    "\"__trans-BtnSpdDecDebounceRoot-BtnSpdDecLongPress-BtnSpdDecOff-1-LongPress to Off\": -1, "
    "\"__trans-BtnSpdDecDebounceRoot-BtnSpdDecOff-BtnSpdDecPrePress-1-Off toPrePress\" : 0, "
    "\"__trans-BtnSpdDecDebounceRoot-BtnSpdDecPrePress-BtnSpdDecOff-1-PrePressto Off\" : -1, "
    "\"__trans-BtnSpdDecDebounceRoot-BtnSpdDecPrePress-BtnSpdDecPress-1-PrePressto Press\" : -1, "
    "\"__trans-BtnSpdDecDebounceRoot-BtnSpdDecPress-BtnSpdDecLongPress-1-Pressto LongPress\" : -1, "
    "\"__trans-BtnSpdDecDebounceRoot-BtnSpdDecPress-BtnSpdDecOff-1-Pressto Off\" : -1, "
    "\"__trans-BtnSpdDecLongPress-BtnSpdDecLongPress-BtnSpdDecLongPress-1-LongPressFeature\" : -1, "
    "\"__trans-BtnSpdDecOff-BtnSpdDecOff-BtnSpdDecOff-1-Off Feature\": 0, "
    "\"__trans-BtnSpdIncDebounceRoot-BtnSpdIncLongPress-BtnSpdIncOff-1-LongPressto Off\" : -1, "
    "\"__trans-BtnSpdIncDebounceRoot-BtnSpdIncOff-BtnSpdIncPrePress-1-Offto PrePress\" : 0, "
    "\"__trans-BtnSpdIncDebounceRoot-BtnSpdIncPrePress-BtnSpdIncOff-1-PrePressto Off\" : -1, "
    "\"__trans-BtnSpdIncDebounceRoot-BtnSpdIncPrePress-BtnSpdIncPress-1-PrePressto Press\" : -1, "
    "\"__trans-BtnSpdIncDebounceRoot-BtnSpdIncPress-BtnSpdIncLongPress-1-Pressto LongPress\" : -1, "
    "\"__trans-BtnSpdIncDebounceRoot-BtnSpdIncPress-BtnSpdIncOff-1-Pressto Off\" : -1, "
    "\"__trans-BtnSpdIncLongPress-BtnSpdIncLongPress-BtnSpdIncLongPress-1-LongPressFeature\" : -1, "
    "\"__trans-BtnSpdIncOff-BtnSpdIncOff-BtnSpdIncOff-1-Off Feature\": 0, "
    "\"__trans-StateAPAParkingIn-StateAPAParkingIn-StateAPAParkingIn-1-PlayHintsWhenParkInAction\":"
    " -1, \"__trans-StateAPAParkingIn-StateAPAParkingIn-StateAPAParkingIn-1-parkin_condition\": "
    "-1, "
    "\"__trans-StateAPAParkingIn-StateAPAParkingIn-StateAPAParkingIn-1-wait_planning_running\": "
    "-1, \"__trans-StateAPAParkingIn-StateAPAParkingIn-StateAPAParkingIn-10-wait_planning_ok\": "
    "-1, "
    "\"__trans-StateAPAParkingOut-StateAPAParkingOut-StateAPAParkingOut-1-"
    "PlayHintsWhenParkOutAction\": -1, "
    "\"__trans-StateAPAParkingOut-StateAPAParkingOut-StateAPAParkingOut-1-parkout_condition\": -1, "
    "\"__trans-StateAPAParkingOut-StateAPAParkingOut-StateAPAParkingOut-10-wait_planning_ok\": -1, "
    "\"__trans-StateAPAParkingPaused-StateAPAParkingPaused-StateAPAParkingPaused-1-"
    "PlayHintsWhenPausedAction\": -1, "
    "\"__trans-StateAPAParkingPaused-StateAPAParkingPaused-StateAPAParkingPaused-1-paused_"
    "condition\": -1, "
    "\"__trans-StateAPASearchingIn-StateAPASearchingIn-StateAPASearchingIn-1-"
    "PlayHintsWhenSearchingInAction\": 1, "
    "\"__trans-StateAPASearchingIn-StateAPASearchingIn-StateAPASearchingIn-1-searching_in_"
    "condition\": 1, "
    "\"__trans-StateAPASearchingOut-StateAPASearchingOut-StateAPASearchingOut-1-"
    "PlayHintsWhenSearchingOutAction\": -1, "
    "\"__trans-StateAPASearchingOut-StateAPASearchingOut-StateAPASearchingOut-1-searching_out_"
    "condition\": -1, "
    "\"__trans-StateAPAStandby-StateAPAStandby-StateAPAStandby-1-standby_condition\": 1, "
    "\"__trans-StateAPAStandby-StateAPAStandby-StateAPAStandby-100-APAParkComplete\": -1, "
    "\"__trans-StateAPAStandby-StateAPAStandby-StateAPAStandby-100-CheckPlanningStopComplete\": 0, "
    "\"__trans-StateAftersalesAC-StateAftersalesAC-StateAftersalesAC-100-6A02Request\": -1, "
    "\"__trans-StateCPActive-StateCPActive-StateCPActive-11-PilotOverrideSignal\": -1, "
    "\"__trans-StateCruising-StateCruisingActive-StateCruisingMRM-100-"
    "CruisingActiveToCruisingMRM\": -1, "
    "\"__trans-StateCruising-StateCruisingPreActive-StateCruisingIn-1-"
    "CruisingPreActiveToCruisingIn\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-"
    "CheckCruisingAbnormal\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-"
    "CheckPlanningStopComplete\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-"
    "CruiseEndHasNoCarSpace\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-"
    "CruiseEndNotFindTargetParkingSpace\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-"
    "CruiseStationaryTimeOut\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-HandleHMIDisp\": "
    "-1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-NPPCompleteFailed\":"
    " -1, "
    "\"__trans-StateCruisingActive-StateCruisingActive-StateCruisingActive-100-"
    "WaitForUserChooseSlotTimeOut\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingIn-StateCruisingPaused-1-"
    "CruisingInToCruisingPaused\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingOut-StateCruisingPaused-1-"
    "CruisingOutToCruisingPaused\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingPaused-StateCruisingIn-1-"
    "CruisingPausedToCruisingIn\": -1, "
    "\"__trans-StateCruisingActive-StateCruisingPaused-StateCruisingOut-1-"
    "CruisingPausedToCruisingOut\": -1, "
    "\"__trans-StateCruisingIn-StateCruisingIn-StateCruisingIn-100-CheckReleaseBrake\": -1, "
    "\"__trans-StateCruisingIn-StateCruisingIn-StateCruisingIn-100-CruiseCompleteFailed\": -1, "
    "\"__trans-StateCruisingIn-StateCruisingIn-StateCruisingIn-100-CruiseCompleteSucceeded\": -1, "
    "\"__trans-StateCruisingIn-StateCruisingIn-StateCruisingIn-100-CruiseStationary\": -1, "
    "\"__trans-StateCruisingIn-StateCruisingIn-StateCruisingIn-100-WaitForUserChooseAPASlot\": -1, "
    "\"__trans-StateCruisingMRM-StateCruisingMRM-StateCruisingMRM-100-ExitCruisingMRM\": -1, "
    "\"__trans-StateCruisingMRM-StateCruisingMRM-StateCruisingMRM-100-UpCruisingMRMLevel\": -1, "
    "\"__trans-StateFunctioning-StateAPASearchingIn-StateManualDrive-1-RequestAPAExit\": -1, "
    "\"__trans-StateFunctioning-StateAPASearchingOut-StateManualDrive-1-RequestAPAExit\": -1, "
    "\"__trans-StateFunctioning-StateAPAStandby-StateManualDrive-1-RequestAPAExit\": -1, "
    "\"__trans-StateFunctioning-StateAPAStandby-StateManualDrive-1-exit_apa\": 0, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-1-ProcessHmiCmd\": 1, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-1-pub_parking_info\": 1, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-100-ProcessAPA\": 1, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-100-ProcessSLIF\": 1, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-100-ProcessSwitch\": 1, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-100-ProcessTLA\": 1, "
    "\"__trans-StateFunctioning-StateFunctioning-StateFunctioning-102-ProcessLidarHeatClean\": 1, "
    "\"__trans-StateFunctioning-StateMPilot-StateAPASearchingIn-4-RequestAPASearchingIn\": 1, "
    "\"__trans-StateFunctioning-StateMPilot-StateAPASearchingOut-2-RequestAPASearchingOut\": -1, "
    "\"__trans-StateFunctioning-StateMPilot-StateRegionLPNP-1-EnableLPNP\" :-1, "
    "\"__trans-StateFunctioning-StateMPilot-StateRegionLPNP-1-EnableLPNPDebug\": -1, "
    "\"__trans-StateFunctioning-StateMPilot-StateRegionRADS-1-EnableRADS\" :1, "
    "\"__trans-StateFunctioning-StateManualDrive-StateAPASearchingIn-3-RequestAPASearchingIn\": "
    "-1, "
    "\"__trans-StateFunctioning-StateManualDrive-StateAPASearchingOut-1-RequestAPASearchingOut\": "
    "-1, \"__trans-StateFunctioning-StateManualDrive-StateMPilot-1-manual_into_mpilot\": 1, "
    "\"__trans-StateFunctioning-StateManualDrive-StateRegionLPNP-1-EnableLPNP\": -1, "
    "\"__trans-StateFunctioning-StateManualDrive-StateRegionLPNP-1-EnableLPNPDebug\": -1, "
    "\"__trans-StateFunctioning-StateManualDrive-StateRegionRADS-1-EnableRADS\": -1, "
    "\"__trans-StateFunctioning-StateRADSDisabled-StateManualDrive-1-ExitParking\": -1, "
    "\"__trans-StateFunctioning-StateRADSStandby-StateManualDrive-1-ExitParking\": -1, "
    "\"__trans-StateFunctioning-StateRegionLPNP-StateManualDrive-1-ExitLPNPDebug\": -1, "
    "\"__trans-StateFunctioning-StateRegionLPNP-StateManualDrive-1-exit_lpnp\": 0, "
    "\"__trans-StateHNPActive-StateHNPActive-StateHNPActive-100-ProcessHDMapSpeed\": -1, "
    "\"__trans-StateHNPActive-StateHNPActive-StateHNPActive-21-HNPOverrideSignal\": -1, "
    "\"__trans-StateLPNPPassive-StateLPNPPassive-StateLPNPPassive-100-EnableLPNP\": -1, "
    "\"__trans-StateLPNPPassive-StateLPNPPassive-StateLPNPPassive-100-EnableLPNPDebug\": -1, "
    "\"__trans-StateLPNPPassive-StateLPNPPassive-StateLPNPPassive-100-RequestMapProvider\": 0, "
    "\"__trans-StateLPNPPassive-StateLPNPPassive-StateLPNPPassive-100-TryGuidanceDisp\": 0, "
    "\"__trans-StateLPNPStandby-StateLPNPStandby-StateLPNPStandby-100-BtnActiveSignalTrigger\": "
    "-1, \"__trans-StateLPNPStandby-StateLPNPStandby-StateLPNPStandby-100-auto_push_display\": -1, "
    "\"__trans-StateLPNPStandby-StateLPNPStandby-StateLPNPStandby-100-update_guide_learn_page\": "
    "-1, \"__trans-StateLPNPStandby-StateLPNPStandby-StateLPNPStandby-100-update_hut_btn\": -1, "
    "\"__trans-StateMLpnpStandby-StateLPNPPassive-StateLPNPStandby-1-LPNPPassiveToLPNPStandby\": "
    "0, \"__trans-StateMLpnpStandby-StateLPNPStandby-StateLPNPPassive-1-LPNPFunctionExit\": -1, "
    "\"__trans-StateMLpnpStandby-StateLPNPStandby-StateLPNPPassive-1-UserGuidenceRequest\": -1, "
    "\"__trans-StateMPilot-StateACCActive-StateMPilotPreActive-10-ACC2Pre2CP\": -1, "
    "\"__trans-StateMPilot-StateACCActive-StateMPilotPreActive-10-MPilotSetDoublePress\": -1, "
    "\"__trans-StateMPilot-StateACCActive-StateMPilotPreActive-15-ACC2Pre2HNP\": -1, "
    "\"__trans-StateMPilot-StateACCActive-StateMPilotPreActive-15-MPilotSetDoublePress\": -1, "
    "\"__trans-StateMPilot-StateCPActive-StateMPilotPreActive-15-CP2Pre2HNP\": -1, "
    "\"__trans-StateMPilot-StateCPActive-StateMPilotPreActive-15-MPilotSetDoublePress\": -1, "
    "\"__trans-StateMPilot-StateCPActive-StateMRMInLaneBrake-90-MRM\" : -1, "
    "\"__trans-StateMPilot-StateForbidden-StateMPilotStandby-80-MPilotStandby\" : -1, "
    "\"__trans-StateMPilot-StateHNPActive-StateMPilotPreActive-10-HNP2Pre2ACC\" : -1, "
    "\"__trans-StateMPilot-StateHNPActive-StateMPilotPreActive-10-HNP2Pre2CP\" : -1, "
    "\"__trans-StateMPilot-StateHNPActive-StateMPilotPreActive-10-SteeringOverride\" :-1, "
    "\"__trans-StateMPilot-StateHNPActive-StateMPilotStandby-10-HNP2Standby\" :-1, "
    "\"__trans-StateMPilot-StateHNPActive-StateMRMPullOver-90-MRM\" : -1, "
    "\"__trans-StateMPilot-StateMPilot-StateMPilot-100-RoutineTask\": 1, "
    "\"__trans-StateMPilot-StateMPilotActive-StateMPilotStandby-85-ActiveToStandby\": -1, "
    "\"__trans-StateMPilot-StateMPilotActive-StateMPilotStandby-87-BrakeOverride\": -1, "
    "\"__trans-StateMPilot-StateMPilotActive-StateMPilotStandby-87-MPilotCancelPress\": -1, "
    "\"__trans-StateMPilot-StateMPilotPreActive-StateACCActive-0-PreActiveToACCActive\": -1, "
    "\"__trans-StateMPilot-StateMPilotPreActive-StateCPActive-10-PreActiveToPilotActive\": -1, "
    "\"__trans-StateMPilot-StateMPilotPreActive-StateHNPActive-15-PreActiveToHNPActive\": -1, "
    "\"__trans-StateMPilot-StateMPilotPreActive-StateMPilotStandby-80-PreActiveToStandby\": -1, "
    "\"__trans-StateMPilot-StateMPilotPreActive-StateMPilotStandby-87-BrakeOverride\": -1, "
    "\"__trans-StateMPilot-StateMPilotPreActive-StateMPilotStandby-87-MPilotCancelPress\": -1, "
    "\"__trans-StateMPilot-StateMPilotStandby-StateMPilotPreActive-49-MPilotResumePress\": -1, "
    "\"__trans-StateMPilot-StateMPilotStandby-StateMPilotPreActive-49-MPilotSetClick\": -1, "
    "\"__trans-StateMPilot-StateMPilotStandby-StateMPilotPreActive-49-MPilotSetDoublePress\": -1, "
    "\"__trans-StateMPilot-StateMPilotStandby-StateMPilotPreActive-80-MPilotSetClick\": -1, "
    "\"__trans-StateMPilot-StateMRM-StateForbidden-100-Fobidden\" : -1, "
    "\"__trans-StateMPilot-StateMRM-StateForbidden-80-MRM2Forbidden\": -1, "
    "\"__trans-StateMPilot-StateMRM-StateForbidden-90-MPilotCancelPress\" : "
    "-1,\"__trans-StateMPilotActiveWarning-StateMPilotActiveWarning-StateMPilotActiveWarning-100-"
    "RoutineTask\": -1, "
    "\"__trans-StateMPilotActiveWarning-StateMPilotActiveWarning-StateNoWarning-10-"
    "StateNoWarning\": -1, "
    "\"__trans-StateMPilotActiveWarning-StateNoWarning-StateWarningLevelA-25-WarningLevelA\": -1, "
    "\"__trans-StateMPilotActiveWarning-StateWarningLevelA-StateNoWarning-20-NoWarning\": -1, "
    "\"__trans-StateMPilotActiveWarning-StateWarningLevelA-StateWarningLevelB-45-WarningLevelB\": "
    "-1, \"__trans-StateMPilotActiveWarning-StateWarningLevelB-StateNoWarning-20-NoWarning\": -1, "
    "\"__trans-StateMPilotActiveWarning-StateWarningLevelB-StateWarningLevelC-65-WarningLevelC\": "
    "-1, \"__trans-StateMPilotActiveWarning-StateWarningLevelC-StateNoWarning-20-NoWarning\": -1, "
    "\"__trans-StateMPilotActiveWarning-StateWarningLevelC-StateWarningLevelMRM-100-"
    "WarningLevelMRM\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateCPActive-StateACCActive-0-ACCActive\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateCPActive-StateACCActive-10-QuitFromPlanning\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateCPActive-StateACCActive-10-SteeringOverride\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-100-"
    "MPilotResumePress\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-100-"
    "RoutineTask\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-100-"
    "ThrottleOverride\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-40-"
    "IndicatorCancelled\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-40-"
    "LeftIndicatorLongActivation\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-40-"
    "RightIndicatorLongActivation\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "CruiseSpeedDecLongPress\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "CruiseSpeedDecShortPress\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "CruiseSpeedIncLongPress\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "CruiseSpeedIncShortPress\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "DecreaseCruiseTimeDistance\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "IncreaseCruiseTimeDistance\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-90-"
    "MPilotSetClick\": -1, "
    "\"__trans-StateMPilotFunctionActive-StateMPilotFunctionActive-StateMPilotFunctionActive-95-"
    "MPilotSetClick\": -1, "
    "\"__trans-StateMPilotStandby-StateACCStandby-StateCPStandby-11-PilotStandby\": 0, "
    "\"__trans-StateMPilotStandby-StateACCStandby-StateHNPStandby-21-HNPStandby\": 0, "
    "\"__trans-StateMPilotStandby-StateACCStandby-StateMPilotNA-41-MPilotNA\": 1, "
    "\"__trans-StateMPilotStandby-StateCPStandby-StateACCStandby-1-ACCStandby\": 1, "
    "\"__trans-StateMPilotStandby-StateCPStandby-StateHNPStandby-21-HNPStandby\": 0, "
    "\"__trans-StateMPilotStandby-StateCPStandby-StateMPilotNA-41-MPilotNA\" :0, "
    "\"__trans-StateMPilotStandby-StateHNPStandby-StateACCStandby-1-ACCStandby\": -1, "
    "\"__trans-StateMPilotStandby-StateHNPStandby-StateCPStandby-11-PilotStandby\": -1, "
    "\"__trans-StateMPilotStandby-StateHNPStandby-StateMPilotNA-41-MPilotNA\": -1, "
    "\"__trans-StateMPilotStandby-StateMPilotNA-StateACCStandby-1-ACCStandby\": 0, "
    "\"__trans-StateMPilotStandby-StateMPilotNA-StateCPStandby-11-PilotStandby\": 0, "
    "\"__trans-StateMPilotStandby-StateMPilotNA-StateHNPStandby-21-HNPStandby\": 0, "
    "\"__trans-StateMPilotStandby-StateMPilotStandby-StateMPilotStandby-100-RoutineTask\": 1, "
    "\"__trans-StateMapping-StateMappingPreActive-StateMappingActive-1-"
    "MappingPreActiveToMappingActive\": -1, "
    "\"__trans-StateMappingActive-StateMappingActive-StateMappingActive-100-FinishMapping\": -1, "
    "\"__trans-StateMappingActive-StateMappingActive-StateMappingActive-100-HandleHMIDisp\": -1, "
    "\"__trans-StatePLAC-StatePLAC-StatePLAC-100-5A02Request\" : -1, "
    "\"__trans-StatePLAC-StatePLAC-StatePLAC-100-5A03Request\": -1, "
    "\"__trans-StatePLAC-StatePLAC-StatePLAC-100-5A04Request\" : -1, "
    "\"__trans-StateRADSActive-StateRADSActive-StateRADSActive-100-PauseRADSCruising\": -1, "
    "\"__trans-StateRADSActive-StateRADSActive-StateRADSActive-100-UpdateConditions\": 1, "
    "\"__trans-StateRADSActive-StateRADSActive-StateRADSActive-100-UpdatePromptStatus\": 1, "
    "\"__trans-StateRADSDisabled-StateRADSDisabled-StateRADSDisabled-100-UpdatePromptStatus\": -1, "
    "\"__trans-StateRADSPaused-StateRADSPaused-StateRADSPaused-100-ContinueRADSCruising\": -1, "
    "\"__trans-StateRADSPaused-StateRADSPaused-StateRADSPaused-100-ResumeAutoDriveState\": -1, "
    "\"__trans-StateRADSPaused-StateRADSPaused-StateRADSPaused-100-UpdatePromptStatus\": -1, "
    "\"__trans-StateRADSPreActive-StateRADSPreActive-StateRADSPreActive-100-UpdatePromptStatus\": "
    "1, \"__trans-StateRADSStandby-StateRADSStandby-StateRADSStandby-100-UpdatePromptStatus\": 1, "
    "\"__trans-StateRegionAPA-StateAPAParkingIn-StateAPAParkingPaused-1-parking_in_to_paused\": "
    "-1, \"__trans-StateRegionAPA-StateAPAParkingIn-StateAPAStandby-1-RequestAPAStop\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingIn-StateAPAStandby-1-parking_in_to_standby\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingOut-StateAPAParkingPaused-1-parking_out_to_paused\": "
    "-1, \"__trans-StateRegionAPA-StateAPAParkingOut-StateAPAStandby-1-RequestAPAStop\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingOut-StateAPAStandby-1-parking_out_to_standby\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingPaused-StateAPAParkingIn-1-RequestAPAParkingResume\": "
    "-1, "
    "\"__trans-StateRegionAPA-StateAPAParkingPaused-StateAPAParkingIn-1-"
    "RequestAPAParkingResumeFromApp\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingPaused-StateAPAParkingOut-1-RequestAPAParkingResume\":"
    " -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingPaused-StateAPAParkingOut-1-"
    "RequestAPAParkingResumeFromApp\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingPaused-StateAPAStandby-1-RequestAPAStop\": -1, "
    "\"__trans-StateRegionAPA-StateAPAParkingPaused-StateAPAStandby-1-paused_to_standby\": -1, "
    "\"__trans-StateRegionAPA-StateAPASearchingIn-StateAPAParkingIn-1-APAParkingInFromLPNP\": 0, "
    "\"__trans-StateRegionAPA-StateAPASearchingIn-StateAPAParkingIn-1-RequestAPAParkingIn\": -1, "
    "\"__trans-StateRegionAPA-StateAPASearchingIn-StateAPAParkingIn-1-RequestAPAParkingInFromApp\":"
    " -1, "
    "\"__trans-StateRegionAPA-StateAPASearchingIn-StateAPAStandby-1-searching_in_to_standby\": 1, "
    "\"__trans-StateRegionAPA-StateAPASearchingOut-StateAPAParkingOut-1-RequestAPAParkingOut\": "
    "-1, "
    "\"__trans-StateRegionAPA-StateAPASearchingOut-StateAPAParkingOut-1-"
    "RequestAPAParkingOutFromApp\": -1, "
    "\"__trans-StateRegionAPA-StateAPASearchingOut-StateAPAStandby-1-searching_out_to_standby\": "
    "-1, \"__trans-StateRegionAPA-StateAPAStandby-StateAPASearchingIn-1-APAStandbyToSearchingIn\": "
    "1, "
    "\"__trans-StateRegionAPA-StateAPAStandby-StateAPASearchingOut-1-APAStandbyToSearchingOut\": "
    "-1, \"__trans-StateRegionAPA-StateRegionAPA-StateRegionAPA-10-CalSpeedRoutineTask\": 1, "
    "\"__trans-StateRegionAPA-StateRegionAPA-StateRegionAPA-10-DriverBrakeMonitor\": 0, "
    "\"__trans-StateRegionLPNP-StateCruisingActive-StateLPNPStandby-1-"
    "CruisingActiveToLPNPStandby\": -1, "
    "\"__trans-StateRegionLPNP-StateCruisingActive-StateLPNPStandby-87-BrakeOverride\": -1, "
    "\"__trans-StateRegionLPNP-StateCruisingActive-StateLPNPStandby-87-QuitCruisingFromAPA\": -1, "
    "\"__trans-StateRegionLPNP-StateCruisingActive-StateLPNPStandby-87-"
    "QuitCruisingFromAPASuccess\": -1, "
    "\"__trans-StateRegionLPNP-StateCruisingActive-StateLPNPStandby-87-QuitCruisingFromAbnormal\": "
    "-1, \"__trans-StateRegionLPNP-StateCruisingActive-StateLPNPStandby-87-QuitCruisingRequest\": "
    "-1, \"__trans-StateRegionLPNP-StateCruisingMRM-StateLPNPStandby-100-QuitCruisingFromMRM\": "
    "-1, "
    "\"__trans-StateRegionLPNP-StateCruisingPreActive-StateLPNPStandby-1-"
    "CruisingPreActiveToLPNPStandby\": -1, "
    "\"__trans-StateRegionLPNP-StateLPNPStandby-StateCruisingPreActive-1-RequestCruising\": -1, "
    "\"__trans-StateRegionLPNP-StateLPNPStandby-StateMappingPreActive-1-"
    "LPNPStandbyToMappingPreActive\": -1, "
    "\"__trans-StateRegionLPNP-StateMappingActive-StateLPNPStandby-1-AbortMapping\": -1, "
    "\"__trans-StateRegionLPNP-StateMappingActive-StateLPNPStandby-1-BackToSilentMapping\": -1, "
    "\"__trans-StateRegionLPNP-StateMappingActive-StateLPNPStandby-1-CancelUserMapping\": -1, "
    "\"__trans-StateRegionLPNP-StateMappingActive-StateLPNPStandby-1-"
    "MappingCompleteSucceedOrFailed\": -1, "
    "\"__trans-StateRegionLPNP-StateMappingPreActive-StateLPNPStandby-1-"
    "MappingPreActiveToLPNPStandby\": -1, "
    "\"__trans-StateRegionLPNP-StateRegionLPNP-StateRegionLPNP-10-CalRampPercentTask\": 1, "
    "\"__trans-StateRegionLPNP-StateRegionLPNP-StateRegionLPNP-100-ExitLPNP\": -1, "
    "\"__trans-StateRegionRADS-StateRADSActive-StateRADSDisabled-50-RADS Activeto Disabled\" : 0, "
    "\"__trans-StateRegionRADS-StateRADSActive-StateRADSPaused-50-RADSActive to Paused\" : 0, "
    "\"__trans-StateRegionRADS-StateRADSActive-StateRADSStandby-50-RADSActive to Standby\" : 0, "
    "\"__trans-StateRegionRADS-StateRADSDisabled-StateRADSStandby-50-RADSDisabled to Standby\" : "
    "-1, \"__trans-StateRegionRADS-StateRADSPaused-StateRADSActive-50-RADSPaused to Active\" : -1, "
    "\"__trans-StateRegionRADS-StateRADSPaused-StateRADSDisabled-50-RADSPaused to Disabled\" : -1, "
    "\"__trans-StateRegionRADS-StateRADSPaused-StateRADSStandby-50-RADSPaused to Standby\" : -1, "
    "\"__trans-StateRegionRADS-StateRADSPreActive-StateRADSActive-50-RADSPreActive to Active\" : "
    "0, \"__trans-StateRegionRADS-StateRADSPreActive-StateRADSDisabled-50-RADSPreActive to "
    "Disabled\" : 0, "
    "\"__trans-StateRegionRADS-StateRADSPreActive-StateRADSStandby-50-RADSPreActive to Standby\" : "
    "0, \"__trans-StateRegionRADS-StateRADSStandby-StateRADSDisabled-50-RADSStandby to Disabled\" "
    ": 0, \"__trans-StateRegionRADS-StateRADSStandby-StateRADSPreActive-50-RADSStandby to "
    "PreActive\" : 1, "
    "\"__trans-StateRegionRADS-StateRegionRADS-StateRegionRADS-100-SendRADSDebugInfo\": 1, "
    "\"__trans-StateRegionRADS-StateRegionRADS-StateRegionRADS-100-StartRADSCruising\": 1, "
    "\"__trans-StateRegionRADS-StateRegionRADS-StateRegionRADS-100-StopRADSCruising\": -1, "
    "\"__trans-StateRegionRADS-StateRegionRADS-StateRegionRADS-100-UpdateRADSHMICmd\": 1, "
    "\"__trans-StateRoot-StateRoot-StateAftersalesAC-100-EnterSystemAftersalesAC\": -1, "
    "\"__trans-StateRoot-StateRoot-StateFunctioning-100-EnterSystemNormal\" :1, "
    "\"__trans-StateRoot-StateRoot-StatePLAC-100-EnterSystemPLAC\" : -1, "
    "\"__trans-StateRoot-StateRoot-StateRoot-100-5A01Request\": -1, "
    "\"__trans-StateRoot-StateRoot-StateRoot-100-6A01Request\" : -1, "
    "\"__trans-acc_infodispHmiDisplayRoot-acc_infodispin-acc_infodispout-1-into out\" : 0, "
    "\"__trans-acc_infodispHmiDisplayRoot-acc_infodispout-acc_infodispin-1-outto in\" : 1, "
    "\"__trans-alc_infodispHmiDisplayRoot-alc_infodispin-alc_infodispout-1-into out\" : 0, "
    "\"__trans-alc_infodispHmiDisplayRoot-alc_infodispout-alc_infodispin-1-outto in\" : -1, "
    "\"__trans-driveoffHmiDisplayRoot-driveoffin-driveoffout-1-in toout\" : 0, "
    "\"__trans-driveoffHmiDisplayRoot-driveoffout-driveoffin-1-out to in\": 1, "
    "\"__trans-driver_monitorHmiDisplayRoot-driver_monitorin-driver_monitorout-1-into out\" : 0, "
    "\"__trans-driver_monitorHmiDisplayRoot-driver_monitorout-driver_monitorin-1-outto in\" : 1, "
    "\"__trans-havp_funct_text_dispHmiDisplayRoot-havp_funct_text_dispin-havp_funct_text_dispout-1-"
    "into out\" : -1, "
    "\"__trans-havp_funct_text_dispHmiDisplayRoot-havp_funct_text_dispout-havp_funct_text_dispin-1-"
    "outto in\" : -1, \"__trans-hwa_infodispHmiDisplayRoot-hwa_infodispin-hwa_infodispout-1-into "
    "out\" : 0, \"__trans-hwa_infodispHmiDisplayRoot-hwa_infodispout-hwa_infodispin-1-outto in\" : "
    "1, \"__trans-hwa_inhibitHmiDisplayRoot-hwa_inhibitin-hwa_inhibitout-1-into out\" : 0, "
    "\"__trans-hwa_inhibitHmiDisplayRoot-hwa_inhibitout-hwa_inhibitin-1-outto in\" : 1, "
    "\"__trans-hwa_takeoverHmiDisplayRoot-hwa_takeoverin-hwa_takeoverout-1-into out\" : 0, "
    "\"__trans-hwa_takeoverHmiDisplayRoot-hwa_takeoverout-hwa_takeoverin-1-outto in\" : 1, "
    "\"__trans-hwa_text_libHmiDisplayRoot-hwa_text_libin-hwa_text_libout-1-into out\" : 0, "
    "\"__trans-hwa_text_libHmiDisplayRoot-hwa_text_libout-hwa_text_libin-1-outto in\" : -1, "
    "\"__trans-hwa_warningHmiDisplayRoot-hwa_warningin-hwa_warningout-1-into out\" : 0, "
    "\"__trans-hwa_warningHmiDisplayRoot-hwa_warningout-hwa_warningin-1-outto in\" : -1, "
    "\"__trans-hwa_warninginfoHmiDisplayRoot-hwa_warninginfoin-hwa_warninginfoout-1-into out\" : "
    "0, \"__trans-hwa_warninginfoHmiDisplayRoot-hwa_warninginfoout-hwa_warninginfoin-1-outto in\" "
    ": -1, "
    "\"__trans-interface_dis_typHmiDisplayRoot-interface_dis_typin-interface_dis_typout-1-into "
    "out\" : -1, "
    "\"__trans-interface_dis_typHmiDisplayRoot-interface_dis_typout-interface_dis_typin-1-outto "
    "in\" : -1, \"__trans-isl_infodispHmiDisplayRoot-isl_infodispin-isl_infodispout-1-into out\" : "
    "0, \"__trans-isl_infodispHmiDisplayRoot-isl_infodispout-isl_infodispin-1-outto in\" : -1, "
    "\"__trans-mrc_infodispHmiDisplayRoot-mrc_infodispin-mrc_infodispout-1-into out\" : 0, "
    "\"__trans-mrc_infodispHmiDisplayRoot-mrc_infodispout-mrc_infodispin-1-outto in\" : 1, "
    "\"__trans-np_infodispHmiDisplayRoot-np_infodispin-np_infodispout-1-into out\" : 0, "
    "\"__trans-np_infodispHmiDisplayRoot-np_infodispout-np_infodispin-1-outto in\" : 1, "
    "\"__trans-np_warninginfoHmiDisplayRoot-np_warninginfoin-np_warninginfoout-1-into out\" : 0, "
    "\"__trans-np_warninginfoHmiDisplayRoot-np_warninginfoout-np_warninginfoin-1-outto in\" : -1, "
    "\"__trans-pilot_takeoverHmiDisplayRoot-pilot_takeoverin-pilot_takeoverout-1-into out\" : 0, "
    "\"__trans-pilot_takeoverHmiDisplayRoot-pilot_takeoverout-pilot_takeoverin-1-outto in\" : -1, "
    "\"__trans-popup_dispHmiDisplayRoot-popup_dispin-popup_dispout-1-into out\" : -1, "
    "\"__trans-popup_dispHmiDisplayRoot-popup_dispout-popup_dispin-1-outto in\" : -1, "
    "\"__trans-tja_infodispHmiDisplayRoot-tja_infodispin-tja_infodispout-1-into out\" : 0, "
    "\"__trans-tja_infodispHmiDisplayRoot-tja_infodispout-tja_infodispin-1-outto in\" : -1, "
    "\"IsAirBagOk\" : 1, \"isHandsOffDetected\" : 1, \"isHandsOnDetected\": 1, \"isImuDateOk\" : "
    "1, \"isrearMirrorOk\" : 1}"
};

const std::string sm_str {
    "{\"active\" : 1, \"children\" : [{\"active\" : 1, \"children\" : [{\"active\" : 0, "
    "\"children\" : [],\"contains_region\" : 0, \"name\" : \"StateManualDrive\"}, {\"active\" : 0, "
    "\"children\" : [{\"active\" : 0, \"children\" : [{\"active\" : 0, \"children\" : [{\"active\" "
    ": 0, \"children\" : [{\"active\" : 0, \"children\" : [], \"contains_region\": 0, \"name\" : "
    "\"StateACCActive\"}, {\"active\" : 0, \"children\" : [], \"contains_region\": 0, \"name\" : "
    "\"StateHNPActive\"}, {\"active\" : 0, \"children\" : [], \"contains_region\": 0, \"name\" : "
    "\"StateCPActive\"}], \"contains_region\" : 0, \"name\" : \"StateMPilotFunctionActive\"}, "
    "{\"active\" : 0, \"children\" : [{\"active\" : 0, \"children\" : [], \"contains_region\": 0, "
    "\"name\" : \"StateNoWarning\"}, {\"active\" : 0, \"children\" : [], \"contains_region\": 0, "
    "\"name\" : \"StateWarningLevelA\"}, {\"active\" : 0, \"children\" : [], \"contains_region\" : "
    "0, \"name\" : \"StateWarningLevelB\"}, {\"active\" : 0, \"children\": [], \"contains_region\" "
    ": 0, \"name\" : \"StateWarningLevelC\"}, {\"active\": 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateWarningLevelMRM\"}], \"contains_region\" : 0, "
    "\"name\" : \"StateMPilotActiveWarning\"}], \"contains_region\": 1, \"name\" : "
    "\"StateMPilotActive\"}, {\"active\" : 0, \"children\" : [{\"active\": 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateACCStandby\"}, {\"active\" : 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateHNPStandby\"}, {\"active\" : 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateCPStandby\"}, {\"active\" : 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateMPilotNA\"}], \"contains_region\" : 0, \"name\" : "
    "\"StateMPilotStandby\"}, {\"active\" : 0,\"children\" : [], \"contains_region\" : 0, \"name\" "
    ": \"StateMPilotPreActive\"}, {\"active\" : 0, \"children\" : [], \"contains_region\" : 0, "
    "\"name\" : \"StateForbidden\"}, {\"active\" : 0, \"children\" : [{\"active\" : 0, "
    "\"children\" : [], \"contains_region\": 0, \"name\" : \"StateMRMPullOver\"}, {\"active\" : 0, "
    "\"children\" : [], \"contains_region\" : 0, \"name\" : \"StateMRMInLaneBrake\"}, {\"active\" "
    ": 0, \"children\" : [], \"contains_region\" : 0, \"name\" : \"StateMRMBlindBrake\"}], "
    "\"contains_region\" : 0, \"name\" : \"StateMRM\"}], \"contains_region\" : 0, \"name\": "
    "\"StateMPilot\"}], \"contains_region\" : 1, \"name\" : \"StateMPilotRegion\"}, {\"active\" : "
    "1, \"children\" : [{\"active\" : 1, \"children\" : [{\"active\": 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateAPAParkingPaused\"}, {\"active\" : 0, \"children\" "
    ": [], \"contains_region\" : 0, \"name\" : \"StateAPASearchingIn\"}, {\"active\" : 0, "
    "\"children\" : [], \"contains_region\" : 0, \"name\" : \"StateAPASearchingOut\"}, {\"active\" "
    ": 0, \"children\" : [], \"contains_region\" : 0, \"name\" : \"StateAPAParkingIn\"}, "
    "{\"active\" : 0, \"children\" : [], \"contains_region\" : 0, \"name\" : "
    "\"StateAPAParkingOut\"}, {\"active\" : 1, \"children\" : [], \"contains_region\" : 0, "
    "\"name\" : \"StateAPAStandby\"}], \"contains_region\" : 0, \"name\" : \"StateRegionAPA\"}, "
    "{\"active\" : 1, \"children\" : [{\"active\" : 0, \"children\" : [{\"active\" : 0, "
    "\"children\" : [],\"contains_region\" : 0, \"name\" : \"StateCruisingPreActive\"}, "
    "{\"active\" :0, \"children\" : [{\"active\" : 0, \"children\" : [], \"contains_region\" : "
    "0,\"name\" : \"StateCruisingIn\"}, {\"active\" : 0, \"children\" : [], \"contains_region\": "
    "0, \"name\" : \"StateCruisingOut\"}, {\"active\" : 0, \"children\" : [], \"contains_region\" "
    ": 0, \"name\" : \"StateCruisingPaused\"}], \"contains_region\": 0, \"name\" : "
    "\"StateCruisingActive\"}, {\"active\" : 0, \"children\" : [],\"contains_region\" : 0, "
    "\"name\" : \"StateCruisingMRM\"}], \"contains_region\": 0, \"name\" : \"StateCruising\"}, "
    "{\"active\" : 0, \"children\" : [{\"active\": 0, \"children\" : [], \"contains_region\" : 0, "
    "\"name\" : \"StateMappingPreActive\"}, {\"active\" : 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateMappingActive\"}], \"contains_region\" : 0, "
    "\"name\" : \"StateMapping\"}, {\"active\" : 1, \"children\": [{\"active\" : 0, \"children\" : "
    "[], \"contains_region\" : 0, \"name\" : \"StateLPNPStandby\"}, {\"active\" : 1, \"children\" "
    ": [], \"contains_region\" : 0,\"name\" : \"StateLPNPPassive\"}], \"contains_region\" : 0, "
    "\"name\" : \"StateMLpnpStandby\"}], \"contains_region\" : 0, \"name\" : \"StateRegionLPNP\"}, "
    "{\"active\" : 1, \"children\" : [{\"active\" : 0, \"children\" : [], \"contains_region\" : 0, "
    "\"name\": \"StateRADSDisabled\"}, {\"active\" : 0, \"children\" : [], \"contains_region\": 0, "
    "\"name\" : \"StateRADSStandby\"}, {\"active\" : 1, \"children\" : [], \"contains_region\" : "
    "0, \"name\" : \"StateRADSPreActive\"}, {\"active\" : 0, \"children\": [], \"contains_region\" "
    ": 0, \"name\" : \"StateRADSActive\"}, {\"active\" :0, \"children\" : [], \"contains_region\" "
    ": 0, \"name\" : \"StateRADSPaused\"}], \"contains_region\" : 0, \"name\" : "
    "\"StateRegionRADS\"}], \"contains_region\": 1, \"name\" : \"StateParking\"}], "
    "\"contains_region\" : 0, \"name\" : \"StateFunctioning\"}, {\"active\" : 0, \"children\" : "
    "[], \"contains_region\" : 0, \"name\" : \"StatePLAC\"}, {\"active\" : 0, \"children\" : [], "
    "\"contains_region\" : 0, \"name\" : \"StateAftersalesAC\"}], \"contains_region\" : 0, "
    "\"name\" : \"StateRoot\"}"
};

const std::string trans_str {
    "[{\"evt_id\" : \"RADS Standby to PreActive\", \"prio\" : 50, \"root\": \"StateRegionRADS\", "
    "\"src\" : \"StateRADSStandby\", \"tgt\" : \"StateRADSPreActive\"}]"
};

static void BM_MJSON_READER(benchmark::State& state) {
    using namespace mff::ep33l::mjson;
    double distance_to_destination;
    bool has_fault;
    uint32_t object_id;
    std::vector<float> polynomial_curve;
    for (auto _ : state) {
        INIT_MJSON_READER(reader, test_str);
        ParseJSON(reader, "destination_info.distance_to_destination",
                        distance_to_destination);
        ParseJSON(reader, "fault_diagnosis_info.has_fault", has_fault);
        ParseJSON(reader, "leadone_info.object_id", object_id);
        ParseJSON(reader, "trajectory_info.polynomial_curve", polynomial_curve);
    }
}
BENCHMARK(BM_MJSON_READER);

static void BM_YYJSON_READER(benchmark::State& state) {
    using namespace mff::ep33l::yjson;
    double distance_to_destination;
    bool has_fault;
    uint32_t object_id;
    std::vector<float> polynomial_curve;
    for (auto _ : state) {
        INIT_YJSON_READER(reader, test_str);
        ParseJSON(reader, "destination_info.distance_to_destination", distance_to_destination);
        ParseJSON(reader, "fault_diagnosis_info.has_fault", has_fault);
        ParseJSON(reader, "leadone_info.object_id", object_id);
        ParseJSON(reader, "trajectory_info.polynomial_curve", polynomial_curve);
        END_YJSON_READER();
    }
}
BENCHMARK(BM_YYJSON_READER);

static void BM_RAPIDJSON_READER(benchmark::State& state) {
    using namespace mff::ep33l::rjson;
    double distance_to_destination;
    bool has_fault;
    uint32_t object_id;
    std::vector<float> polynomial_curve;
    for (auto _ : state) {
        INIT_RJSON_READER(reader, test_str);
        ParseJSON(reader, "destination_info.distance_to_destination", distance_to_destination);
        ParseJSON(reader, "fault_diagnosis_info.has_fault", has_fault);
        ParseJSON(reader, "leadone_info.object_id", object_id);
        ParseJSON(reader, "trajectory_info.polynomial_curve", polynomial_curve);
        END_RJSON_READER();
    }
}
BENCHMARK(BM_RAPIDJSON_READER);

// static void BM_RAPIDJSON_READER_STR(benchmark::State& state) {
//     using namespace mff::ep33l::rjson;
//     double distance_to_destination;
//     bool has_fault;
//     uint32_t object_id;
//     std::vector<float> polynomial_curve;
//     for (auto _ : state) {
//         INIT_RJSON_READER_STR(reader, test_str);
//         ParseJSON(reader, "destination_info.distance_to_destination", distance_to_destination);
//         ParseJSON(reader, "fault_diagnosis_info.has_fault", has_fault);
//         ParseJSON(reader, "leadone_info.object_id", object_id);
//         ParseJSON(reader, "trajectory_info.polynomial_curve", polynomial_curve);
//         END_RJSON_READER();
//     }
// }
// BENCHMARK(BM_RAPIDJSON_READER_STR);

// static void BM_RAPIDJSON_READER_CONST(benchmark::State& state) {
//     using namespace mff::ep33l::rjson;
//     double distance_to_destination;
//     bool has_fault;
//     uint32_t object_id;
//     std::vector<float> polynomial_curve;
//     for (auto _ : state) {
//         INIT_RJSON_READER_CONST(reader, test_str);
//         ParseJSON(reader, "destination_info.distance_to_destination", distance_to_destination);
//         ParseJSON(reader, "fault_diagnosis_info.has_fault", has_fault);
//         ParseJSON(reader, "leadone_info.object_id", object_id);
//         ParseJSON(reader, "trajectory_info.polynomial_curve", polynomial_curve);
//         END_RJSON_READER();
//     }
// }
// BENCHMARK(BM_RAPIDJSON_READER_CONST);

static void BM_YYJSON_WRITER(benchmark::State& state) {
    using namespace mff::ep33l::yjson;
    for (auto _ : state) {
        yyjson_mut_doc* doc = yyjson_mut_doc_new(nullptr);
        yyjson_mut_val* root = yyjson_mut_obj(doc);
        yyjson_mut_doc_set_root(doc, root);

        auto current_location = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_real(doc, current_location, "latitude", 1.2);
        yyjson_mut_obj_add_real(doc, current_location, "longitude", 3.4);
        auto current_location_tag = yyjson_mut_str(doc, "current_location");
        yyjson_mut_obj_put(root, current_location_tag, current_location);

        auto current_road_info = yyjson_mut_obj(doc);
        yyjson_mut_obj_add_uint(doc, current_road_info, "road_class", 10);
        yyjson_mut_obj_add_uint(doc, current_road_info, "road_form", 1111);
        yyjson_mut_obj_add_sint(doc, current_road_info, "road_type", 222);
        yyjson_mut_obj_add_sint(doc, current_road_info, "main_side_road_status", 3);
        auto current_road_info_tag = yyjson_mut_str(doc, "current_road_info");
        yyjson_mut_obj_put(root, current_road_info_tag, current_road_info);

        auto debug = yyjson_mut_obj(doc);
        auto info = yyjson_mut_raw(doc, test_str.data());
        auto info_tag = yyjson_mut_str(doc, "info");
        yyjson_mut_obj_put(debug, info_tag, info);

        auto cm = yyjson_mut_raw(doc, cm_str.data());
        auto cm_tag = yyjson_mut_str(doc, "cm");
        yyjson_mut_obj_put(debug, cm_tag, cm);

        auto sm = yyjson_mut_raw(doc, sm_str.data());
        auto sm_tag = yyjson_mut_str(doc, "sm");
        yyjson_mut_obj_put(debug, sm_tag, sm);

        auto trans = yyjson_mut_raw(doc, trans_str.data());
        auto trans_tag = yyjson_mut_str(doc, "trans");
        yyjson_mut_obj_put(debug, trans_tag, trans);

        auto debug_tag = yyjson_mut_str(doc, "debug");
        yyjson_mut_obj_put(root, debug_tag, debug);

        char* json = yyjson_mut_write(doc, 0, nullptr);
        free(json);
        yyjson_mut_doc_free(doc);
    }
}
BENCHMARK(BM_YYJSON_WRITER);

static void BM_RAPIDJSON_WRITER(benchmark::State& state) {
    using namespace mff::ep33l::rjson;
    for (auto _ : state) {
        rapidjson::StringBuffer str_buffer;
        rapidjson::Writer<rapidjson::StringBuffer> writer(str_buffer);
        writer.StartObject();

        writer.Key("current_location");
        writer.StartObject();
        writer.Key("latitude");
        writer.Double(1.2);
        writer.Key("longitude");
        writer.Double(3.4);
        writer.EndObject();

        writer.Key("current_road_info");
        writer.StartObject();
        writer.Key("road_class");
        writer.Uint(10);
        writer.Key("road_form");
        writer.Uint(1111);
        writer.Key("road_type");
        writer.Uint(222);
        writer.Key("main_side_road_status");
        writer.Uint(3);
        writer.EndObject();

        writer.Key("debug");
        writer.StartObject();
        writer.Key("info");
        writer.RawValue(test_str.data(), test_str.size(), rapidjson::Type::kObjectType);
        writer.Key("cm");
        writer.RawValue(cm_str.data(), cm_str.size(), rapidjson::Type::kObjectType);
        writer.Key("sm");
        writer.RawValue(sm_str.data(), sm_str.size(), rapidjson::Type::kObjectType);
        writer.Key("trans");
        writer.RawValue(trans_str.data(), trans_str.size(), rapidjson::Type::kArrayType);
        writer.EndObject();

        writer.EndObject();
    }
}
BENCHMARK(BM_RAPIDJSON_WRITER);

BENCHMARK_MAIN();
