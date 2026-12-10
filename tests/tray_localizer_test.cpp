#include "t170/vision/tray_localizer.h"
#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#else
#include <opencv2/aruco.hpp>
#endif
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <set>
#include <stdexcept>

using namespace wrist_servo;
void require(bool ok,const char *reason) {if(!ok) throw std::runtime_error(reason);}
CameraFrameData blank_frame() {
    CameraFrameData f;f.ok=true;f.width=1280;f.height=720;
    f.K={900,0,640,0,900,360,0,0,1};f.color_bgr.resize(f.width*f.height*3,220);return f;
}
std::vector<cv::Point2f> pixels(const CameraFrameData &f,const Eigen::Matrix4d &base_camera,
                               const Eigen::Matrix4d &base_tray,const std::vector<Eigen::Vector2d> &xy) {
    std::vector<cv::Point3f> xyz;const Eigen::Matrix4d camera_tray=base_camera.inverse()*base_tray;
    for(const auto &p:xy) {
        const Eigen::Vector4d c=camera_tray*Eigen::Vector4d(p.x(),p.y(),0,1);
        xyz.emplace_back(c.x(),c.y(),c.z());
    }
    cv::Mat k(3,3,CV_64F,const_cast<double*>(f.K.data())),d(1,5,CV_64F,const_cast<double*>(f.dist.data()));
    std::vector<cv::Point2f> out;cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),k,d,out);return out;
}
CameraFrameData render(const TrayTarget &target,const Eigen::Matrix4d &actual,const Eigen::Matrix4d &camera,
                       bool markers=false,const std::set<int> &only={},double distortion=0) {
    auto f=blank_frame();f.dist[0]=distortion;f.dist[1]=-distortion*.3;
    cv::Mat image(f.height,f.width,CV_8UC3,f.color_bgr.data());
    for(int r=1;r<=target.board.rows;++r) for(int c=1;c<=target.board.cols;++c) {
        if(r==target.row && c==target.col) continue; // the target is completely hidden
        if(!only.empty() && !only.count(r*100+c)) continue;
        std::vector<Eigen::Vector2d> circle;
        const auto center=target.board.hole(r,c);
        for(int i=0;i<180;++i) {
            const double a=i*2*std::acos(-1)/180;
            circle.push_back(center+target.board.radius_m*Eigen::Vector2d(std::cos(a),std::sin(a)));
        }
        const auto projected=pixels(f,camera,actual,circle);std::vector<cv::Point> contour;
        for(const auto &p:projected) contour.emplace_back(cvRound(p.x),cvRound(p.y));
        cv::fillConvexPoly(image,contour,cv::Scalar(25,25,25),cv::LINE_AA);
    }
    if(markers) {
#if CV_VERSION_MAJOR>4 || (CV_VERSION_MAJOR==4 && CV_VERSION_MINOR>=7)
        auto dictionary=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_1000);
#else
        auto dictionary=*cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_1000);
#endif
        const double half=target.board.marker_pitch_m*.5,h=target.board.marker_side_m*.5;
        const std::vector<Eigen::Vector2d> centers{{half,half},{half,-half},{-half,half},{-half,-half}};
        int slot=0;
        for(const auto &center:centers) {
            cv::Mat marker;
#if CV_VERSION_MAJOR>4 || (CV_VERSION_MAJOR==4 && CV_VERSION_MINOR>=7)
            cv::aruco::generateImageMarker(dictionary,slot%2 ? 2 : 100,200,marker);
#else
            cv::aruco::drawMarker(cv::makePtr<cv::aruco::Dictionary>(dictionary),slot%2 ? 2 : 100,200,marker);
#endif
            ++slot;
            const auto dst=pixels(f,camera,actual,{center+Eigen::Vector2d(h,h),center+Eigen::Vector2d(h,-h),
                                                  center+Eigen::Vector2d(-h,-h),center+Eigen::Vector2d(-h,h)});
            const std::vector<cv::Point2f> src{{0,0},{199,0},{199,199},{0,199}};
            cv::Mat projected;cv::warpPerspective(marker,projected,cv::getPerspectiveTransform(src,dst),image.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT,cv::Scalar(255));
            cv::Mat dark;cv::threshold(projected,dark,80,255,cv::THRESH_BINARY_INV);image.setTo(cv::Scalar(0,0,0),dark);
        }
    }
    return f;
}
void test_logged_affine_correspondences() {
    TrayPlaceVisionConfig cfg;
    TrayBoardGeometry board;
    const std::vector<std::pair<int,int>> rc{{3,1},{3,2},{4,1},{4,2},{5,1}};
    const std::vector<Eigen::Vector2d> shifts{{-.01511,-.00729},{-.01976,-.01447},
        {-.00657,-.01083},{-.01222,-.01818},{.00221,-.01422}};
    std::vector<Eigen::Vector2d> from,to;
    for(std::size_t i=0;i<rc.size();++i) {
        from.push_back(board.hole(rc[i].first,rc[i].second));to.push_back(from.back()+shifts[i]);
    }
    auto fit=fit_neighbor_grid(from,to,board.hole(2,1),board.pitch_m,cfg);
    require(fit.valid && fit.model=="neighbor_affine" && fit.inliers.size()==5,
            "11/05 logged correspondence set still rejected as a translation");
    // Analytic known affine fixture with one bad association; independent of fitter.
    from.clear();to.clear();
    Eigen::Matrix2d transform;transform<<.89,-.06,.045,.90;
    Eigen::Vector2d shift(.002,-.003);
    for(int r=2;r<=4;++r) for(int c=2;c<=4;++c) {
        auto p=board.hole(r,c);from.push_back(p);to.push_back(transform*p+shift);
    }
    to.back()+=Eigen::Vector2d(.040,-.035);
    const auto goal=board.hole(3,3);
    fit=fit_neighbor_grid(from,to,goal,board.pitch_m,cfg);
    require(fit.valid && fit.model=="neighbor_affine" && fit.inliers.size()==8 &&
            (fit.target-(transform*goal+shift)).norm()<1e-5,"affine outlier/target accuracy regression");
    std::vector<Eigen::Vector2d> line{{-.075,0},{0,0},{.075,0}},observed;
    for(auto p:line) observed.push_back(.9*p+shift);
    fit=fit_neighbor_grid(line,observed,{0,.05},board.pitch_m,cfg);
    require(fit.valid && fit.model=="neighbor_similarity","collinear points produced unsupported affine");
    observed.clear();for(auto p:from) observed.push_back(1.9*p);
    require(!fit_neighbor_grid(from,observed,goal,board.pitch_m,cfg).valid,"implausible scale accepted");
}

void test_field_correspondence_replay(const std::string &path) {
    const auto root=YAML::LoadFile(path);TrayBoardGeometry board;TrayPlaceVisionConfig cfg;
    int accepted=0,rejected=0;
    for(const auto &frame:root["frames"]) {
        std::vector<Eigen::Vector2d> from,to;
        for(const auto &p:frame["pairs"]) {
            from.push_back(board.hole(p["row"].as<int>(),p["col"].as<int>()));
            to.push_back(from.back()+Eigen::Vector2d(p["dx_m"].as<double>(),p["dy_m"].as<double>()));
        }
        const auto target=board.hole(frame["target_row"].as<int>(),frame["target_col"].as<int>());
        const auto fit=fit_neighbor_grid(from,to,target,board.pitch_m,cfg);
        if(fit.valid) ++accepted;
        else {++rejected;std::cout<<"field pair reject session="<<frame["session"]<<" "<<fit.detail<<'\n';}
    }
    std::cout<<"11/05 logged candidate replay accepted="<<accepted<<" rejected="<<rejected<<'\n';
    // This is candidate-model coverage, NOT a raw-image or physical placement score.
    require(accepted>=30,"structured field candidate model recovery regressed");
}

int main(int argc,char **argv) {
    try {
        require(argc==3,"board and logged fixture paths required");
        test_field_correspondence_replay(argv[2]);
        test_logged_affine_correspondences();
        TrayBoardGeometry board;std::string error;require(load_tray_board(argv[1],board,error),"actual board did not load");
        Eigen::Matrix4d actual=Eigen::Matrix4d::Identity(),camera=Eigen::Matrix4d::Identity();
        camera(1,1)=camera(2,2)=-1;camera(2,3)=.5;
        std::vector<TrayAnchor> anchors;
        for(int r=1;r<=6;++r) for(int c=1;c<=6;++c) {
            const auto xy=board.hole(r,c);anchors.push_back({r,c,Eigen::Vector3d(xy.x(),xy.y(),0)});
        }
        TrayTarget target;require(make_tray_target(anchors,board,3,4,target,error),"head anchor fit failed");
        require((target.base_from_tray-actual).norm()<1e-9,"head row/column coordinate convention changed");
        TrayPlaceVisionConfig cfg;cfg.enabled=true;cfg.xy_only=false;cfg.global_acquisition=false;cfg.partial_rims=false;
        auto seed=target;seed.base_from_tray(0,3)=.010;seed.base_from_tray(1,3)=-.008;
        TrayLocalizer localizer;localizer.reset(seed,cfg);
        auto frame=render(target,actual,camera);
        const auto start=std::chrono::steady_clock::now();
        auto located=localizer.locate(frame,camera);
        std::cout << "neighbor result=" << located.reason << " source=" << located.source << " n=" << located.neighbors
                  << " residual=" << located.reprojection_px << '\n';
        require(located.valid && located.neighbors>=4,"hidden-target neighbor homography failed");
        const auto expected=pixels(frame,camera,actual,{board.hole(target.row,target.col)})[0];
        require((located.pixel-Eigen::Vector2d(expected.x,expected.y)).norm()<1.5,"virtual target center inaccurate");
        // A visible target is not required, even with only two neighbors.
        localizer.reset(seed,cfg);auto two=render(target,actual,camera,false,{303,404});
        auto sparse=localizer.locate(two,camera);
        require(sparse.valid && sparse.translation_only && sparse.neighbors==2,"two-neighbor translation fallback failed");
        require((sparse.pixel-Eigen::Vector2d(expected.x,expected.y)).norm()<1.5,"two-neighbor target drifted");
        auto partial=two;
        const auto occluded=pixels(partial,camera,actual,{board.hole(3,3)})[0];
        cv::Mat partial_image(partial.height,partial.width,CV_8UC3,partial.color_bgr.data());
        cv::rectangle(partial_image,cv::Rect(cvRound(occluded.x)-45,cvRound(occluded.y)-45,46,90),cv::Scalar(220,220,220),cv::FILLED);
        localizer.reset(seed,cfg);
        require(!localizer.locate(partial,camera).valid,"partially occluded neighbor rim was accepted as complete");
        auto invisible=blank_frame();
        require(!localizer.locate(invisible,camera).valid,"invisible tray produced a fresh observation");
        // A partial arc must not stand in for a reliable neighbor rim.
        localizer.reset(seed,cfg);
        auto one=render(target,actual,camera,false,{303});
        require(!localizer.locate(one,camera).valid,"single ambiguous neighbor accepted");
        // Perspective and lens distortion: render physical circles, not ideal image ellipses.
        actual.block<3,3>(0,0)=(Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitY())*
                                               Eigen::AngleAxisd(.10,Eigen::Vector3d::UnitX())).toRotationMatrix();
        seed=target;seed.base_from_tray=actual;seed.base_from_tray(0,3)+=.006;
        seed.base_from_tray.block<3,3>(0,0)=Eigen::AngleAxisd(.05,Eigen::Vector3d::UnitX()).toRotationMatrix()*actual.block<3,3>(0,0);
        localizer.reset(seed,cfg);auto tilted=render(target,actual,camera,false,{},.12);
        const auto perspective=localizer.locate(tilted,camera);
        const auto true_pixel=pixels(tilted,camera,actual,{board.hole(target.row,target.col)})[0];
        std::cout << "perspective=" << perspective.reason << " n=" << perspective.neighbors << '\n';
        require(perspective.valid && (perspective.pixel-Eigen::Vector2d(true_pixel.x,true_pixel.y)).norm()<2,
                "rectified-circle perspective/distortion correction failed");
        // Visible markers must not participate or veto neighbor-only wrist localization.
        actual.block<3,3>(0,0)=Eigen::AngleAxisd(std::acos(-1),Eigen::Vector3d::UnitZ()).toRotationMatrix();
        seed=target;seed.base_from_tray=actual;seed.base_from_tray(0,3)+=.010;
        localizer.reset(seed,cfg);auto marked=render(target,actual,camera,true);
        auto decoded=localizer.locate(marked,camera);
        std::cout << "markers=" << decoded.reason << " corners=" << decoded.marker_corners << '\n';
        require(decoded.valid && decoded.marker_corners==0 && decoded.neighbors>=4,
                "visible markers interfered with neighbor-only localization");
        localizer.reset(seed,cfg);
        auto markers_only=render(target,actual,camera,true,{999});
        auto marker_pose=localizer.locate(markers_only,camera);
        require(!marker_pose.valid && marker_pose.marker_corners==0,
                "wrist marker-only frame substituted for neighbor evidence");
        // Camera moves continuously; the same physical hole identity remains locked.
        camera(0,3)=.012;camera(2,3)=.42;
        auto moved=render(target,actual,camera,true);
        auto tracked=localizer.locate(moved,camera);
        const auto moved_pixel=pixels(moved,camera,actual,{board.hole(target.row,target.col)})[0];
        require(tracked.valid && (tracked.pixel-Eigen::Vector2d(moved_pixel.x,moved_pixel.y)).norm()<2,
                "moving camera reused a stale pixel or changed target identity");
        auto flipped=moved;
        cv::Mat flipped_image(flipped.height,flipped.width,CV_8UC3,flipped.color_bgr.data());
        cv::rotate(flipped_image,flipped_image,cv::ROTATE_180);
        flipped.K[2]=flipped.width-1-flipped.K[2];flipped.K[5]=flipped.height-1-flipped.K[5];
        flipped.dist[2]=-flipped.dist[2];flipped.dist[3]=-flipped.dist[3];
        Eigen::Matrix4d optical=Eigen::Matrix4d::Identity();optical(0,0)=optical(1,1)=-1;
        seed=target;seed.base_from_tray=actual;localizer.reset(seed,cfg);
        const auto left_view=localizer.locate(flipped,camera*optical);
        require(left_view.valid && (left_view.pixel-Eigen::Vector2d(flipped.width-1-moved_pixel.x,flipped.height-1-moved_pixel.y)).norm()<2,
                "left-camera 180-degree calibrated image convention changed");
        // Production mode: head plane Z/normal stay fixed while camera height changes.
        actual=Eigen::Matrix4d::Identity();camera=Eigen::Matrix4d::Identity();
        camera(1,1)=camera(2,2)=-1;camera(2,3)=.45;
        seed=target;seed.base_from_tray=actual;seed.base_from_tray(0,3)=.008;
        cfg.xy_only=true;localizer.reset(seed,cfg);
        for(double camera_z:{.45,.40,.35}) {
            camera(2,3)=camera_z;
            auto image=render(target,actual,camera);
            auto fixed=localizer.locate(image,camera);
            const auto want=pixels(image,camera,actual,{board.hole(target.row,target.col)})[0];
            require(fixed.valid && (fixed.pixel-Eigen::Vector2d(want.x,want.y)).norm()<2,
                    "XY-only moving-camera localization failed");
            require(std::abs(fixed.plane_z_m)<1e-10,"XY-only localization changed tray Z");
        }
        // Biased coarse depth/yaw must not require a translation-only fit.
        auto biased=target;biased.base_from_tray=Eigen::Matrix4d::Identity();
        biased.base_from_tray(2,3)=.040;
        biased.base_from_tray.block<3,3>(0,0)=Eigen::AngleAxisd(.05,Eigen::Vector3d::UnitZ()).toRotationMatrix();
        localizer.reset(biased,cfg);
        for(double x:{0.0,.006,.012}) {
            camera(0,3)=x;
            auto view=render(target,actual,camera);
            auto corrected=localizer.locate(view,camera);
            auto truth=pixels(view,camera,actual,{board.hole(target.row,target.col)})[0];
            require(corrected.valid && corrected.source=="neighbor_affine" &&
                (corrected.pixel-Eigen::Vector2d(truth.x,truth.y)).norm()<2.5,
                "affine image localization failed with biased coarse depth/yaw or camera XY motion");
        }
        camera(0,3)=0;
        // A rejected fit must explain its limit and log individual neighbor shifts.
        auto diagnostic_cfg=cfg;diagnostic_cfg.affine_enabled=false;diagnostic_cfg.max_plane_update_m=.0001;
        localizer.reset(seed,diagnostic_cfg);
        const auto rejected=localizer.locate(render(target,actual,camera),camera);
        require(!rejected.valid && rejected.reason=="tray_neighbor_fit_rejected" &&
                rejected.detail.find("shift_limit")!=std::string::npos &&
                rejected.detail.find("_shift_mm=")!=std::string::npos,
                "neighbor fit rejection lost actionable diagnostics");
        // Real fixture has colored annuli, not filled black circles. Outer/inner radii
        // deliberately disagree with the old fixed-radius gray-edge detector.
        auto orange=blank_frame();cv::Mat orange_image(orange.height,orange.width,CV_8UC3,orange.color_bgr.data());
        for(auto rc:std::vector<std::pair<int,int>>{{3,3},{4,4}}) {
            const auto center=board.hole(rc.first,rc.second);
            auto draw=[&](double ratio,cv::Scalar color) {
                std::vector<Eigen::Vector2d> ring;
                for(int i=0;i<180;++i) {
                    const double a=i*2*std::acos(-1)/180;
                    ring.push_back(center+ratio*board.radius_m*Eigen::Vector2d(std::cos(a),std::sin(a)));
                }
                std::vector<cv::Point> contour;
                for(auto p:pixels(orange,camera,actual,ring)) contour.emplace_back(cvRound(p.x),cvRound(p.y));
                cv::fillConvexPoly(orange_image,contour,color,cv::LINE_AA);
            };
            draw(1.35,cv::Scalar(35,105,230));draw(.65,cv::Scalar(25,25,25));
        }
        cv::GaussianBlur(orange_image,orange_image,{5,5},1.1);
        localizer.reset(seed,cfg);const auto rims=localizer.locate(orange,camera);
        const auto want=pixels(orange,camera,actual,{board.hole(target.row,target.col)})[0];
        require(rims.valid && rims.neighbors==2 && (rims.pixel-Eigen::Vector2d(want.x,want.y)).norm()<2,
                "orange annulus RGB localization failed");
        seed.occupied_holes={303};localizer.reset(seed,cfg);
        const auto occupied=localizer.locate(orange,camera);
        require(occupied.valid && occupied.skipped_occupied==1,
                "reliable orange tray rim at an occupied location was discarded");
        // Faded yellow, low-saturation annuli must retain neighbor localization.
        auto faded=orange;
        cv::Mat faded_bgr(faded.height,faded.width,CV_8UC3,faded.color_bgr.data()),faded_hsv;
        cv::cvtColor(faded_bgr,faded_hsv,cv::COLOR_BGR2HSV);
        for(int y=0;y<faded_hsv.rows;++y)for(int x=0;x<faded_hsv.cols;++x) {
            auto &p=faded_hsv.at<cv::Vec3b>(y,x);
            if(p[1]>85 && p[2]>65)p=cv::Vec3b(32,45,205);
        }
        cv::cvtColor(faded_hsv,faded_bgr,cv::COLOR_HSV2BGR);
        localizer.reset(seed,cfg);const auto worn=localizer.locate(faded,camera);
        require(worn.valid && worn.neighbors==2 && (worn.pixel-Eigen::Vector2d(want.x,want.y)).norm()<2,
                "pale yellow neighbor rings failed tracking");
        localizer.reset(seed,cfg);
        const auto metal_only=localizer.locate(render(target,actual,camera,false,{303,404}),camera);
        require(!metal_only.valid,"gray metal/part edge at an occupied location became a tray landmark");
        const auto elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        std::cout << "tray_localizer: hidden target, sparse support, lost features, perspective, distortion, marker independence and moving camera passed; fixture suite ms=" << elapsed << '\n';
    } catch(const std::exception &ex) {std::cerr << "tray_localizer FAIL: " << ex.what() << '\n';return 1;}
}
