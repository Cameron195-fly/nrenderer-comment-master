#include "ui/views/SceneView.hpp"
#include "asset/SceneBuilder.hpp"

// 场景视图实现文件
// 实现了场景设置界面的功能

namespace NRenderer
{
    // 构造函数
    // 初始化场景视图
    SceneView::SceneView(const Vec2& position, const Vec2& size, UIContext& uiContext, Manager& manager)
        : View                  (position, size, uiContext, manager)  // 调用基类构造函数
        , currComponentSelected (-1)                                  // 初始化当前选中组件为-1
    {
    }

    // 开始绘制场景设置窗口
    void SceneView::drawBeginWindow() {
        ImGui::Begin("Render Settings", nullptr, windowFlag);  // 创建渲染设置窗口
    }

    // 绘制场景设置界面
    void SceneView::draw() {
        cameraSetting();     // 相机设置
        ImGui::Separator();  // 分隔线
        renderSetting();     // 渲染设置
        ImGui::Separator();  // 分隔线
        ambientSetting();    // 环境光设置
        ImGui::Separator();  // 分隔线
        componentSetting();  // 组件设置
    }

    // 相机设置界面
    void SceneView::cameraSetting() {
        auto& camera = manager.renderSettingsManager.camera;
        ImGui::TextUnformatted("Camera:");
        float floatStep = 0.1;  // 浮点数调整步长

        // 相机参数输入
        ImGui::InputFloat3("Position", &camera.position.x);        // 相机位置
        ImGui::InputFloat3("Up", &camera.up.x);                   // 上方向
        ImGui::InputFloat3("LookAt", &camera.lookAt.x);           // 观察点
        ImGui::InputScalar("Fov", ImGuiDataType_Float, &camera.fov, &floatStep, NULL);                  // 视场角
        ImGui::InputScalar("Aspect", ImGuiDataType_Float, &camera.aspect, &floatStep, NULL);            // 宽高比
        ImGui::InputScalar("Aperture", ImGuiDataType_Float, &camera.aperture, &floatStep, NULL);        // 光圈大小
        ImGui::InputScalar("FocusDistance", ImGuiDataType_Float, &camera.focusDistance, &floatStep, NULL);  // 焦距

        // 一键切换到漫反射康奈尔盒的相机参数（实验四：光子映射使用）
        if (ImGui::Button("Cornell Box Camera Preset")) {
            camera.position      = {0.f, 0.f, 0.f};
            camera.up            = {0.f, 1.f, 0.f};
            camera.lookAt        = {0.f, 0.f, 1028.f};
            camera.fov           = 40.f;
            camera.aspect        = 1.f;
            camera.aperture      = 0.f;
            camera.focusDistance = 0.1f;
        }
    }

    // 渲染设置界面
    void SceneView::renderSetting() {
        int intStep = 1;  // 整数调整步长
        auto& rs = manager.renderSettingsManager.renderSettings;
        ImGui::TextUnformatted("Render Settings:");

        // 渲染参数输入
        ImGui::InputScalar("Width", ImGuiDataType_U32, &rs.width, &intStep, NULL, "%u");            // 渲染宽度
        ImGui::InputScalar("Height", ImGuiDataType_U32, &rs.height, &intStep, NULL, "%u");          // 渲染高度
        ImGui::InputScalar("Depth", ImGuiDataType_U32, &rs.depth, &intStep, NULL, "%u");            // 光线追踪深度
        ImGui::InputScalar("Sample Nums", ImGuiDataType_U32, &rs.samplesPerPixel, &intStep, NULL, "%u");  // 采样数量

        // 光子映射相关参数（实验四）
        unsigned int photonStep = 1000;  // 光子数量常用步长
        ImGui::InputScalar("Photon Nums", ImGuiDataType_U32, &rs.photonCount, &photonStep, NULL, "%u");    // 光子数量 10000 ~ 100000
        ImGui::InputScalar("Photon K", ImGuiDataType_U32, &rs.photonNeighbors, &intStep, NULL, "%u");      // 密度估计近邻光子数

        // 大作业 A1 · M4：积分器
        //   Direct      = 直接光采样 + 单次递归（M1–M3 的行为，默认值，保证既有证据可复现）
        //   PathTracing = NEE + MIS + 俄罗斯轮盘 + 可命中光源（M4 的新积分器）
        ImGui::Separator();
        static const char* kIntegratorNames[] = {
            "Direct (M1-M3: light sampling + 1 bounce)",
            "PathTracing (M4: NEE + MIS + Russian roulette)"
        };
        int integratorIndex = (rs.integrator == 1) ? 1 : 0;
        if (ImGui::Combo("Integrator##IntegratorCombo", &integratorIndex, kIntegratorNames, 2)) {
            rs.integrator = integratorIndex;
        }
        if (rs.integrator == 1) {
            // M4 的三个技术开关：关掉任一项就能出"消融对照图"
            ImGui::Checkbox("NEE##PtNee", &rs.ptNee);
            ImGui::SameLine();
            ImGui::Checkbox("MIS##PtMis", &rs.ptMis);
            ImGui::SameLine();
            ImGui::Checkbox("Russian roulette##PtRr", &rs.ptRr);
            ImGui::TextUnformatted("  pathtrace: area lights become hit-able, IBL diffuse term is off");
        }

        // 大作业 A1 · M6：色彩管理
        //   Legacy = clamp + sqrt（M1–M5 的行为，默认）
        //   ACES   = ACES filmic 色调映射 + sRGB OETF（高光平滑压向 1，保留层次）
        //   Exposure = 线性域曝光，在色调映射之前乘
        ImGui::Separator();
        static const char* kToneMapNames[] = {
            "Legacy: clamp + sqrt (M1-M5)",
            "ACES filmic + sRGB OETF"
        };
        int toneMapIndex = (rs.toneMap == 1) ? 1 : 0;
        if (ImGui::Combo("Tone Mapping##ToneMapCombo", &toneMapIndex, kToneMapNames, 2)) {
            rs.toneMap = toneMapIndex;
        }
        ImGui::InputFloat("Exposure##ExposureInput", &rs.exposure, 0.1f, 1.0f, "%.2f");
        if (rs.exposure < 0.0f) rs.exposure = 0.0f;

        // 大作业 A1 · M1：渲染完成后保存图片
        // 目录来自环境变量 NR_RENDER_OUT（由 render_M1.bat 设置），这里只填文件名，
        // 所以同一个会话里连续渲染多张图，只要改这一格，不需要重启程序。
        ImGui::Separator();
        ImGui::Checkbox("Save Image##SaveImageCheck", &rs.saveImage);
        if (rs.saveImage) {
            // 输出目录：第一次显示时按「环境变量 NR_RENDER_OUT → 由 exe 路径推出的 doc/evidence/M1」初始化
            static char dirBuf[512] = {0};
            static char nameBuf[256] = {0};
            static bool inited = false;
            if (!inited) {
                const char* env = getenv("NR_RENDER_OUT");
                if (env && *env) {
                    strncpy(dirBuf, env, sizeof(dirBuf) - 1);
                }
                else if (_pgmptr) {
                    string exeDir = _pgmptr;
                    const auto slash = exeDir.find_last_of("\\/");
                    if (slash != string::npos) exeDir = exeDir.substr(0, slash);
                    // exe 在 code/out/build/x64-Release 下，往上四级是仓库根
                    string guess = exeDir + "\\..\\..\\..\\..\\doc\\evidence\\M1";
                    char full[512] = {0};
                    if (_fullpath(full, guess.c_str(), sizeof(full) - 1)) {
                        strncpy(dirBuf, full, sizeof(dirBuf) - 1);
                    }
                }
                inited = true;
            }

            ImGui::InputText("Dir##SaveImageDir", dirBuf, sizeof(dirBuf));
            ImGui::InputText("File Name##SaveImageName", nameBuf, sizeof(nameBuf));
            rs.saveDir = dirBuf;
            rs.saveFileName = nameBuf;
            ImGui::TextUnformatted("render end -> Dir\\File Name (png/bmp by extension)");
            // 大作业 A1 · M6：额外写一份线性 HDR（.pfm，与上面的文件名同名）
            ImGui::Checkbox("Save HDR (.pfm)##SaveHdrCheck", &rs.saveHdr);
        }
    }

    // 环境光设置界面
    void SceneView::ambientSetting() {
        auto& as = manager.renderSettingsManager.ambientSettings;
        ImGui::TextUnformatted("Ambient:");

        // 环境光类型选择
        const string typeStr[2] = {"Constant", "Environment Map"};
        int curr = as.type == AmbientSettings::Type::CONSTANT ? 0 : 1;
        if(ImGui::BeginCombo("Type##AmbientSettings", typeStr[curr].c_str())) {
            for (int i=0; i<2; i++) {
                bool selected = curr == i;
                if (ImGui::Selectable((typeStr[i]+"##AmbientTypeItem").c_str(), &selected)) {
                    as.type = i == 0 ? AmbientSettings::Type::CONSTANT : AmbientSettings::Type::ENVIROMENT_MAP;
                    curr = i;
                }    
            }
            ImGui::EndCombo();
        }

        // 根据环境光类型显示不同设置
        if (curr == 0) {
            // 常量环境光设置
            ImGui::ColorEdit3("Ambient", &as.ambient.r, ImGuiColorEditFlags_Float);
        }
        else if (curr == 1) {
            // 环境贴图设置
            auto& v = as.mapTexture;
            if (ImGui::BeginCombo("Map Texture##AmbientEMAPTex", v.valid()? manager.assetManager.asset.textureItems[v.index()].name.c_str() : "")) {
                for (int i=0; i < manager.assetManager.asset.textureItems.size(); i++) {
                    bool selected = v.valid() ? (i == v.index()) : false;
                    if (ImGui::Selectable(manager.assetManager.asset.textureItems[i].name.c_str(), &selected)) {
                        v.setIndex(i);
                    }
                }
                ImGui::EndCombo();
            }
        }
    }

    // 渲染组件设置界面
    void SceneView::componentSetting() {
        ImGui::TextUnformatted("Render Component:");

        // 获取可用的渲染组件列表
        auto&& components = getServer().componentFactory.getComponentsInfo("Render");
        auto& componentManager = manager.componentManager;
        auto& state = uiContext.state;

        // 渲染组件选择下拉框
        string comboPre = currComponentSelected != -1 && currComponentSelected < components.size() ?
            components[currComponentSelected].name : "";
        if (ImGui::BeginCombo("Render Component##SceneView", comboPre.c_str())) {
            for(int i=0; i<components.size(); i++) {
                bool selected = i == currComponentSelected;
                if (ImGui::Selectable((to_string(i+1) + ". " + components[i].name + "##SceneView").c_str(), &selected)) {
                    currComponentSelected = i;
                }
            }
            ImGui::EndCombo();
        }

        // 显示选中组件的描述
        if (currComponentSelected != -1 && currComponentSelected < components.size()) {
            ImGui::TextWrapped(components[currComponentSelected].description.c_str());
        }

        // 渲染按钮
        if (ImGui::Button("Render")) {
            if (currComponentSelected != -1 && currComponentSelected < components.size()) {
                // 创建场景并执行渲染
                auto& rs = manager.renderSettingsManager;
                SceneBuilder sceneBuilder{manager.assetManager.asset, rs.renderSettings, rs.ambientSettings, rs.camera};
                componentManager.exec<RenderComponent>(components[currComponentSelected], sceneBuilder.build());
            }
            else {
                getServer().logger.error("No render component is selected!");  // 未选择渲染组件时显示错误
            }
        }
    }

} // namespace NRenderer
