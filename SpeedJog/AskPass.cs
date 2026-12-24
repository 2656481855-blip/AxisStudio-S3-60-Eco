using System;
using System.IO;
using System.Security.Cryptography;
using System.Text;
class AskPass {
    static int Main() {
        try {
            string path=Environment.GetEnvironmentVariable("SPEEDJOG_CREDENTIAL_FILE");
            byte[] raw=ProtectedData.Unprotect(File.ReadAllBytes(path),null,DataProtectionScope.CurrentUser);
            Console.WriteLine(Encoding.UTF8.GetString(raw));
            Array.Clear(raw,0,raw.Length);
            return 0;
        } catch { return 1; }
    }
}
