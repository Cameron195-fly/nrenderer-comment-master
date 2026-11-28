// 光子映射渲染器 —— 渲染组件适配器（实验四）
//
// 一个组件 DLL 里通过下面的注册器注册三个渲染器，在界面的
// "Render Settings -> Render Component" 下拉框里可以看到它们：
//   1. PhotonMapping      : 使用光子图渲染整幅图像（两遍法）
//   2. PhotonMapViewer    : 光子图可视化（把光子逐个投影成点云图像）
//   3. PhotonEnergyAudit  : 不同光子数量下的能量守恒统计（并输出 2x2 对比图）

#include "component/RenderComponent.hpp"
#include "server/Server.hpp"

#include "Renderer.hpp"
#include "VertexTransformer.hpp"

using namespace std;
using namespace NRenderer;
using namespace PhotonMapping;

namespace PhotonMapping
{
    // 适配器：把 RenderMode 包装成框架的 RenderComponent
    class Adapter : public RenderComponent
    {
    private:
        RenderMode mode;

    public:
        explicit Adapter(RenderMode mode)
            : mode(mode)
        {}

        void render(SharedScene spScene) override {
            // 1. 把物体从局部坐标变换到世界坐标（顺便把网格展开成三角形）
            VertexTransformer::exec(spScene);

            // 2. 建图 + 渲染
            PhotonMappingRenderer renderer{spScene, mode};
            auto result = renderer.render();

            // 3. 把结果送到屏幕显示
            auto [pixels, width, height] = result;
            getServer().screen.set(pixels, width, height);

            renderer.release(result);
        }
    };
}

namespace
{
    // 渲染器描述信息（会显示在界面里，告诉使用者该选哪个场景文件）
    // 注意：这里全部用英文，避免某些编译配置下源码编码不是 UTF-8 时中文变成问号
    const string mappedDescription =
        "Photon mapping renderer (exp4). Two passes: first build a global photon map from the area light,"
        " then render from the camera - direct lighting by area-light sampling, indirect lighting by"
        " density estimation on the photon map.\n\n"
        "Scene: resource/photon_mapping_cornell.scn (diffuse Cornell box)\n"
        "Photon count: Render Settings -> Photon Nums (10000 ~ 100000)\n"
        "Density estimation K: Photon K";

    const string splatDescription =
        "Photon map viewer (exp4). Project every photon of the built photon map onto the image plane and"
        " colour it by its flux, so you can see how the photon density changes with the photon count.\n\n"
        "Scene: resource/photon_mapping_cornell.scn\n"
        "Photon count: Render Settings -> Photon Nums (10000 ~ 100000)";

    const string auditDescription =
        "Energy conservation audit (exp4). Builds the photon map with 10000/20000/30000/50000/60000/80000/100000"
        " photons, prints for each one the emitted energy, RR-absorbed / escaped / truncated energy and the flux"
        " stored in the photon map, then prints the conservation summary; it also outputs a 2x2 comparison image.\n\n"
        "Scene: resource/photon_mapping_cornell.scn";

    // 注册三个渲染器
    // 注意：不用 REGISTER_RENDERER 宏，原因见实验三的说明——
    // 宏会在全局作用域定义同名结构体，一个 DLL 里多处展开时 MSVC 会按 COMDAT 合并，
    // 导致所有注册对象共用同一个构造函数；放进匿名命名空间后各自是内部链接，互不影响。
    struct PhotonMappingRegistrar
    {
        PhotonMappingRegistrar() {
            auto& factory = getServer().componentFactory;
            try {
                factory.registerComponent("Render", "PhotonMapping", mappedDescription,
                    []() -> NRenderer::SharedInstance { return make_shared<PhotonMapping::Adapter>(RenderMode::PHOTON_MAPPED); });
            }
            catch (const string& message) {
                getServer().logger.warning(string("register renderer PhotonMapping failed: ") + message);
            }
            catch (...) {
                getServer().logger.warning("register renderer PhotonMapping failed: unknown exception");
            }

            try {
                factory.registerComponent("Render", "PhotonMapViewer", splatDescription,
                    []() -> NRenderer::SharedInstance { return make_shared<PhotonMapping::Adapter>(RenderMode::PHOTON_SPLAT); });
            }
            catch (const string& message) {
                getServer().logger.warning(string("register renderer PhotonMapViewer failed: ") + message);
            }
            catch (...) {
                getServer().logger.warning("register renderer PhotonMapViewer failed: unknown exception");
            }

            try {
                factory.registerComponent("Render", "PhotonEnergyAudit", auditDescription,
                    []() -> NRenderer::SharedInstance { return make_shared<PhotonMapping::Adapter>(RenderMode::ENERGY_AUDIT); });
            }
            catch (const string& message) {
                getServer().logger.warning(string("register renderer PhotonEnergyAudit failed: ") + message);
            }
            catch (...) {
                getServer().logger.warning("register renderer PhotonEnergyAudit failed: unknown exception");
            }
        }
    };

    static const PhotonMappingRegistrar photonMappingRegistrarInstance;
}
