#include <fstream>
#include <iostream>
#include <stdexcept>

// Reuse the example's file-local rig mapping and FBX keyframe interpolation.
// These translation units are only included here in the standalone demo build.
#define main originalTestMain
#include "../../test/main.cpp"
#undef main
#include "../../test/src/ikrigretargetapi.cpp"

namespace
{
void writeRig(std::ostream &stream, SoulSkeleton &skeleton, USkeleton &rig)
{
    std::vector<FTransform> reference;
    IKRigUtils::FPoseToGlobal(skeleton, rig.refpose, reference);
    stream << skeleton.joints.size() << '\n';
    for (size_t i = 0; i < skeleton.joints.size(); ++i)
    {
        const auto &joint = skeleton.joints[i];
        const auto position = reference[i].GetTranslation();
        stream << joint.name << ' ' << joint.parentId << ' ' << position.x << ' ' << position.y << ' '
               << position.z << '\n';
    }
}

void writePose(std::ostream &stream, const std::vector<FTransform> &pose)
{
    for (const auto &joint : pose)
    {
        const auto p = joint.GetTranslation();
        const auto q = joint.GetRotation();
        stream << p.x << ' ' << p.y << ' ' << p.z << ' ' << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w
               << '\n';
    }
}

SoulScene &requireScene(FBXRW &reader)
{
    auto scene = reader.getSoulScene();
    if (!scene || scene->skmeshes.empty() || !scene->skmeshes.front())
    {
        throw std::runtime_error("FBX file has no skeleton mesh");
    }
    return *scene;
}

void capture(const std::string &folder, const std::string &clip)
{
    auto sample = case_Flair();
    if (clip == "hip")
    {
        sample.srcAnimationFile = "Robot Hip Hop Dance.fbx";
    }
    auto &config = sample.config;
    FBXRW animation;
    FBXRW sourcePose;
    FBXRW avatar;
    FBXRW targetPose;
    animation.readPureSkeletonWithDefualtMesh(folder + sample.srcAnimationFile, config.SourceRootBone);
    sourcePose.readPureSkeletonWithDefualtMesh(folder + sample.srcTPoseFile, config.SourceRootBone);
    avatar.readSkeletonMesh(folder + sample.targetFile);
    targetPose.readSkeletonMesh(folder + sample.targetTPoseFile);

    auto &sourceScene = requireScene(animation);
    auto &targetScene = requireScene(avatar);
    auto &sourceRef = requireScene(sourcePose);
    auto &targetRef = requireScene(targetPose);
    auto &source = *sourceScene.skmeshes.front();
    auto &target = *targetScene.skmeshes.front();
    USkeleton sourceRig;
    USkeleton targetRig;
    IKRigUtils::getUSkeletonFromMesh(sourceRef, *sourceRef.skmeshes.front(), sourceRig, config.SourceCoord,
                                     config.WorkCoord);
    IKRigUtils::alignUSKWithSkeleton(sourceRig, source.skeleton, sourceRef, sourceScene);
    IKRigUtils::getUSkeletonFromMesh(targetRef, *targetRef.skmeshes.front(), targetRig, config.TargetCoord,
                                     config.WorkCoord);
    IKRigUtils::alignUSKWithSkeleton(targetRig, target.skeleton, targetRef, targetScene);
    auto asset = IKRigUtils::createIKRigAsset(config, source.skeleton, target.skeleton, sourceRig, targetRig);
    UIKRetargetProcessor processor;
    processor.Initialize(&sourceRig, &targetRig, asset.get(), false);

    std::vector<SoulPose> frames;
    buildPoseAnimationByInterpolation(sourceScene, source, source.animation, frames);
    std::ofstream stream;
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream.open(clip + ".txt");
    stream.precision(10);
    stream << frames.size() << ' ' << source.animation.ticksPerSecond << '\n';
    writeRig(stream, source.skeleton, sourceRig);
    writeRig(stream, target.skeleton, targetRig);

    auto conversion = IKRigUtils::getFTransformFromCoord(config.SourceCoord, config.WorkCoord);
    std::vector<FTransform> local;
    std::vector<FTransform> global;
    for (auto &frame : frames)
    {
        IKRigUtils::SoulPose2FPose(frame, local);
        IKRigUtils::LocalFPoseCoordConvert(conversion, config.SourceCoord, config.WorkCoord, local);
        IKRigUtils::FPoseToGlobal(source.skeleton, local, global);
        // Match the sample's empty speed curves and zero time step.
        const auto &result = processor.RunRetargeter(global, {}, 0.0f);
        writePose(stream, global);
        writePose(stream, result);
    }
    stream.close();
}
} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: capture <model directory>\n";
        return 1;
    }
    try
    {
        const std::string folder = std::string(argv[1]) + "/";
        capture(folder, "hip");
        capture(folder, "flair");
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
