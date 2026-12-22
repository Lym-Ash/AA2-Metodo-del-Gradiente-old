using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

namespace AA2.EditorTools
{
    /// <summary>Compila el ejecutable de Windows usado para la demo/vídeo.</summary>
    public static class BuildPlayer
    {
        [MenuItem("AA2/Build Windows (demo)")]
        public static void BuildWindows()
        {
            string output = Path.Combine(
                Directory.GetParent(Application.dataPath).FullName,
                "Builds",
                "AA2_DocOck.exe");
            Directory.CreateDirectory(Path.GetDirectoryName(output));

            EditorBuildSettings.scenes = new[]
            {
                new EditorBuildSettingsScene(ArmSceneBuilder.ScenePath, true)
            };

            BuildPlayerOptions options = new BuildPlayerOptions
            {
                scenes = new[] { ArmSceneBuilder.ScenePath },
                locationPathName = output,
                target = BuildTarget.StandaloneWindows64,
                options = BuildOptions.None
            };

            BuildReport report = BuildPipeline.BuildPlayer(options);
            if (report.summary.result != BuildResult.Succeeded)
            {
                string fail = "[AA2] BUILD FAILED — " + report.summary.result;
                Debug.LogError(fail);
                if (Application.isBatchMode) throw new Exception(fail);
                return;
            }

            Debug.Log("[AA2] BUILD OK — " + output + " (" + report.summary.totalSize + " bytes)");
        }
    }
}
