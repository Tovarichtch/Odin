/*
 *  ██████╗ ██████╗ ██╗███╗   ██╗
 * ██╔═══██╗██╔══██╗██║████╗  ██║
 * ██║   ██║██║  ██║██║██╔██╗ ██║
 * ██║   ██║██║  ██║██║██║╚██╗██║
 * ╚██████╔╝██████╔╝██║██║ ╚████║
 *  ╚═════╝ ╚═════╝ ╚═╝╚═╝  ╚═══╝
 *
 * Copyright (C) 2026 Réda Chérif-Touil
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

package org.odin_emu.odin;

import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.os.Environment;
import android.provider.Settings;
import android.system.Os;
import android.widget.Toast;
import java.io.File;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import org.libsdl.app.SDLActivity;

/* SDL's activity, which runs libmain.so, given the folder Odin/ of the phone
 * (ODIN_ANDROID_FOLDER) and the data of the APK unpacked (ODIN_ANDROID_DATA) */
public class OdinActivity extends SDLActivity {
    @Override
    protected void onCreate(Bundle state) {
        final File folder = new File(Environment.getExternalStorageDirectory(), "Odin");
        final File data = new File(getFilesDir(), "odin");

        /* Before SDL, which keeps the environment it first sees */
        try {
            unpack("odin", data);
            Os.setenv("ODIN_ANDROID_FOLDER", folder.getPath(), true);
            Os.setenv("ODIN_ANDROID_DATA", data.getPath(), true);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
        super.onCreate(state);
        /* The access to Odin/ asked once, then Odin opened again */
        if (!Environment.isExternalStorageManager()) {
            Toast.makeText(this, "Allow Odin to manage all files, then open it again", Toast.LENGTH_LONG).show();
            startActivity(new Intent(Settings.ACTION_MANAGE_APP_ALL_FILES_ACCESS_PERMISSION,
                                     Uri.parse("package:" + getPackageName())));
            finish();
        }
        folder.mkdirs();
    }

    /* An asset copied, a folder of them with all it holds */
    private void unpack(String path, File to) throws Exception {
        final String[] names = getAssets().list(path);

        if (names.length == 0) {
            try (InputStream in = getAssets().open(path)) {
                Files.copy(in, to.toPath(), StandardCopyOption.REPLACE_EXISTING);
            }
            return;
        }
        to.mkdirs();
        for (String name : names)
            unpack(path + "/" + name, new File(to, name));
    }
}
