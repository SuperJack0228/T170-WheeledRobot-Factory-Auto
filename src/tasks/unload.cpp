#include "internal/runtime.h"
#include "t170/telemetry/dispatch_metrics.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace orch {
int dispatch_unload(DispatchClient &client)
{
    TaskPoints points;
    const int points_rc=retry_action("获取作业站点",[&]{
        points=read_task_points();return task_points_ready(dispatch_msg::TASK_UNLOAD,points)?0:kDispatchPointsMissing;
    },[]{return 0;});
    if(points_rc!=0)return points_rc;
    StationOverride stations(g_move_cfg.chassis);
    g_move_cfg.chassis.out_station = points.unload;
    g_move_cfg.chassis.tray2_station = points.well;
    std::cout << "[dispatch] 下料：" << points.unload
              << " 不申请，到站拍一次按抓取窗口抓，然后去 " << points.well
              << " 放置。放完再发 " << dispatch_msg::DONE
              << "。空抓后再拍：倒件上报文字说明并等待选择；立件再抓一次；没有空孔再报满盘\n";
    board_step("去传送带二");
    if (!belt_ready_to_pick(g_move_cfg.chassis.out_station, g_move_cfg.conveyor2, "下料"))
    {
        const int ready_rc = retry_action("传送带抓取：导航与准备",[&]{return drive_belt_ready(
            g_move_cfg.chassis.out_station, g_move_cfg.conveyor2, "dispatch_unload");},
            [&]{return recover_belt_ready(g_move_cfg.conveyor2);});
        if (ready_rc != 0)
            return ready_rc;
    }
    const int pick_rc=retry_action("传送带抓取",[&]{
        const int code=dispatch_pick_pair(
        client, apply_pick_well, dispatch_msg::APPLY_PICK_WELL, dispatch_msg::PICK_WELL,
        g_move_cfg.conveyor2, g_move_cfg.chassis.out_station, "belt2_grasp",
        true, true, "下料左手抓取", "下料右手抓取",
        g_move_cfg.chassis.tray2_station, true);
        if(code==0 && !g_hw->last_grasped_r && !g_hw->last_grasped_l)return -35;
        return code;
    },[&]{return recover_belt_ready(g_move_cfg.conveyor2);});
    if (pick_rc != 0)
        return pick_rc;
    const bool hold_r = g_hw->last_grasped_r;
    const bool hold_l = g_hw->last_grasped_l;
    int place_rc = 0;
    if (hold_r || hold_l)
    {
        bool released_r=false,released_l=false;
        place_rc=retry_action("料盘放置",[&]() -> int {
            const bool right=hold_r && !released_r,left=hold_l && !released_l;
            if(!right && !left)return 0;
            const int code=vision_place_tray2(right,left,false);
            released_r=released_r || g_hw->last_placed_r;
            released_l=released_l || g_hw->last_placed_l;
            g_hw->last_placed_r=released_r;g_hw->last_placed_l=released_l;
            if(code==0 && ((right && !released_r) || (left && !released_l)))return -38;
            return code;
        },recover_tray_ready);
        if(place_rc!=0)return place_rc;
        if (g_unload_empty_known && g_unload_empty_right + g_unload_empty_left <= 0)
        {
            std::cout << "[dispatch] 下料盘已经没有空孔\n";
            board_tray2(0, 0);
            dispatch_send(
                client, dispatch_msg::WELL_DONE_MATERIAL_FULL, client.well_done_material_full());
            g_unload_empty_known = false;
        }
    }
    else
        std::cout << "[dispatch] 这次没有抓到成品，不去 " << points.well << " 放\n";
    // Positive native values mean no hole / partial placement, not success.
    // Require release confirmation for every part held before placement.
    if (place_rc != 0 || (!hold_l && !hold_r) ||
        (hold_l && !g_hw->last_placed_l) || (hold_r && !g_hw->last_placed_r) ||
        g_hw->last_grasped_l || g_hw->last_grasped_r)
    {
        std::cerr << "[dispatch] 下料未确认全部放下，不发送 DONE，原地待命\n";
        board_note("warn", "下料未全部放置，未上报任务完成");
        return kDispatchHoldStay;
    }
    const int done_rc = dispatch_report(client, DispatchNote::Mission, "下料");
    if (done_rc != 0)
        return done_rc;
    std::cout << "[dispatch] 下料完成，停在当前位置\n";
    return 0;
}
}
