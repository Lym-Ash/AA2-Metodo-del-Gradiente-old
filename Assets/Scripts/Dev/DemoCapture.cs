using System;
using System.Collections;
using System.IO;
using AA2.Game;
using UnityEngine;

namespace AA2.Dev
{
    /// <summary>
    /// Grabador automático del vídeo de demostración. Solo se activa si el
    /// ejecutable recibe el argumento "-demoCapture". Captura la pantalla
    /// (incluido el HUD de OnGUI) a 1280x720 a 30 fps con Time.captureFramerate
    /// y cierra la aplicación al terminar. Los fotogramas se montan con ffmpeg.
    /// </summary>
    public class DemoCapture : MonoBehaviour
    {
        const int Fps = 30;
        const int TotalFrames = 600;
        const int RestartFrame = 300;
        const string Argument = "-demoCapture";

        public static string OutputDir
        {
            get { return Path.GetFullPath(Path.Combine(Application.dataPath, "..", "DemoFrames")); }
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        static void Bootstrap()
        {
            if (!HasArgument(Argument)) return;

            Application.runInBackground = true;
            Time.captureFramerate = Fps;

            if (Directory.Exists(OutputDir)) Directory.Delete(OutputDir, true);
            Directory.CreateDirectory(OutputDir);

            GameObject go = new GameObject("DemoCapture");
            DontDestroyOnLoad(go);
            go.AddComponent<DemoCapture>();
        }

        static bool HasArgument(string flag)
        {
            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length; i++)
            {
                if (args[i] == flag) return true;
            }
            return false;
        }

        IEnumerator Start()
        {
            GameManager manager = null;
            int captured = 0;

            for (int frame = 0; frame < TotalFrames; frame++)
            {
                if (frame == 1) manager = FindAnyObjectByType<GameManager>();
                if (frame == RestartFrame && manager != null) manager.Restart();

                if (frame >= 3)
                {
                    yield return new WaitForEndOfFrame();

                    Texture2D texture = ScreenCapture.CaptureScreenshotAsTexture();
                    File.WriteAllBytes(
                        Path.Combine(OutputDir, "f_" + captured.ToString("D5") + ".png"),
                        texture.EncodeToPNG());
                    Destroy(texture);
                    captured++;
                }
                else
                {
                    yield return null;
                }
            }

            Debug.Log("[AA2] DEMO CAPTURE DONE — frames=" + captured);
            Application.Quit();
        }
    }
}
