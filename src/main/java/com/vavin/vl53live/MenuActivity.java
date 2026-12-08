package com.vavin.vl53live;

import android.app.Activity;
import android.content.Intent;
import android.os.Bundle;
import android.view.Gravity;
import android.widget.*;

public final class MenuActivity extends Activity {
    private int dp(int n) { return Math.round(n * getResources().getDisplayMetrics().density); }
    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        getWindow().setStatusBarColor(0xff151515);
        getWindow().setNavigationBarColor(0xff151515);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setGravity(Gravity.CENTER_VERTICAL);
        root.setPadding(dp(24), dp(24), dp(24), dp(24));
        root.setBackgroundColor(0xff101215);
        TextView title = new TextView(this);
        title.setText("S25 Ultra LiDAR");
        title.setTextSize(26);
        title.setTextColor(0xffeeeeee);
        root.addView(title);
        TextView prompt = new TextView(this);
        prompt.setText("Выберите режим сканирования");
        prompt.setTextColor(0xffbbbbbb);
        prompt.setTextSize(15);
        prompt.setPadding(0, dp(8), 0, dp(24));
        root.addView(prompt);
        Button depth = new Button(this);
        depth.setAllCaps(false);
        depth.setText("Глубинное сканирование (ARCore + ToF)");
        depth.setTextColor(0xff101215);
        depth.getBackground().mutate().setTint(0xff7fd4a0);
        root.addView(depth, new LinearLayout.LayoutParams(-1, dp(64)));
        TextView depthHint = new TextView(this);
        depthHint.setText("Рекомендуется: плотная глубина ARCore, масштаб по ToF, объёмная реконструкция");
        depthHint.setTextColor(0xff9aa0a6);
        depthHint.setTextSize(12);
        depthHint.setPadding(dp(4), dp(4), 0, dp(16));
        root.addView(depthHint);
        Button normal = new Button(this);
        normal.setAllCaps(false);
        normal.setText("Обычное сканирование");
        root.addView(normal, new LinearLayout.LayoutParams(-1, dp(56)));
        CheckBox assist = new CheckBox(this);
        assist.setId(0x10010001);
        assist.setText("Уточнять модель нейросетью (Depth Anything V2)");
        assist.setTextColor(0xffeeeeee);
        assist.setChecked(false);
        root.addView(assist, new LinearLayout.LayoutParams(-1, -2));
        CheckBox legacy=new CheckBox(this);
        legacy.setId(0x10010002);
        legacy.setText("Прежняя модель геометрии ToF (для сравнения)");
        legacy.setTextColor(0xffeeeeee);
        legacy.setChecked(false);
        root.addView(legacy,new LinearLayout.LayoutParams(-1,-2));
        normal.setOnClickListener(v -> {
            Intent intent = new Intent(this, MainActivity.class);
            intent.putExtra(MainActivity.EXTRA_NEURAL_ASSIST, assist.isChecked());
            intent.putExtra(MainActivity.EXTRA_LEGACY_TOF,legacy.isChecked());
            startActivity(intent);
        });
        depth.setOnClickListener(v -> {
            Intent intent = new Intent(this, MainActivity.class);
            intent.putExtra(MainActivity.EXTRA_DEPTH_FUSION, true);
            intent.putExtra(MainActivity.EXTRA_NEURAL_ASSIST, assist.isChecked());
            intent.putExtra(MainActivity.EXTRA_LEGACY_TOF, legacy.isChecked());
            startActivity(intent);
        });
        Button surface=new Button(this);
        surface.setAllCaps(false);surface.setText("Поверхностное сканирование (эксперимент)");
        surface.setOnClickListener(v->{
            Intent intent=new Intent(this,MainActivity.class);
            intent.putExtra(MainActivity.EXTRA_SURFACE_ATLAS,true);
            intent.putExtra(MainActivity.EXTRA_NEURAL_ASSIST,false);
            intent.putExtra(MainActivity.EXTRA_LEGACY_TOF,legacy.isChecked());
            startActivity(intent);
        });
        root.addView(surface,new LinearLayout.LayoutParams(-1,dp(64)));
        Button replay = new Button(this);
        replay.setAllCaps(false);
        replay.setText("Пересчитать сохранённый скан");
        replay.setOnClickListener(v -> chooseRaw());
        LinearLayout.LayoutParams rp = new LinearLayout.LayoutParams(-1, dp(56));
        rp.topMargin = dp(12);
        root.addView(replay, rp);
        Button macro = new Button(this);
        macro.setAllCaps(false);
        macro.setText("Макросканирование");
        macro.setEnabled(false);
        LinearLayout.LayoutParams mp = new LinearLayout.LayoutParams(-1, dp(56));
        mp.topMargin = dp(20);
        root.addView(macro,mp);
        Button settings=new Button(this);
        settings.setAllCaps(false);settings.setText("Настройки");
        settings.setOnClickListener(v->new android.app.AlertDialog.Builder(this).setTitle("Настройки")
            .setItems(new String[]{"Смещение камеры относительно сенсора"},(d,i)->CalibrationSettings.show(this)).show());
        root.addView(settings,new LinearLayout.LayoutParams(-1,dp(52)));
        setContentView(root);
    }

    private void chooseRaw() {
        java.io.File[] files = RawScan.list(getExternalFilesDir("raw"));
        if (files.length == 0) {
            Toast.makeText(this, "Сохранённых сканов пока нет. Сырые данные записываются при каждом сканировании", Toast.LENGTH_LONG).show();
            return;
        }
        String[] names = new String[files.length];
        java.text.SimpleDateFormat date = new java.text.SimpleDateFormat("d MMM HH:mm", java.util.Locale.getDefault());
        for (int i = 0; i < files.length; i++) {
            String mode;
            try {
                RawScan.Header h = RawScan.header(files[i]);
                mode = h.depth() ? "глубинный": h.atlas() ? "поверхностный": "обычный";
            }
            catch (java.io.IOException e) {
                mode = "повреждён";
            }
            names[i] = date.format(new java.util.Date(files[i].lastModified())) + " • " + mode + " • "
                + Math.max(1, files[i].length() >> 20) + " МБ";
        }
        new android.app.AlertDialog.Builder(this).setTitle("Сохранённые сканы").setItems(names, (d, i) -> rawActions(files[i])).show();
    }
    private void rawActions(java.io.File file) {
        String[] actions = {"Пересчитать", "Пересчитать с нейросетью", "Сохранить копию в Загрузки", "Удалить"};
        new android.app.AlertDialog.Builder(this).setTitle(file.getName()).setItems(actions, (d, i) -> {
            if (i <= 1) {
                Intent intent = new Intent(this, MainActivity.class);
                intent.putExtra(MainActivity.EXTRA_REPLAY, file.getAbsolutePath());
                intent.putExtra(MainActivity.EXTRA_NEURAL_ASSIST, i == 1);
                startActivity(intent);
            }
            else if (i == 2) exportRaw(file);
            else new android.app.AlertDialog.Builder(this).setMessage("Удалить " + file.getName() + "?")
                .setPositiveButton("Удалить", (x, y) -> file.delete()).setNegativeButton("Отмена", null).show();
        }).show();
    }
    private void exportRaw(java.io.File file) {
        new Thread(() -> {
            String result;
            android.content.ContentValues v = new android.content.ContentValues();
            v.put(android.provider.MediaStore.Downloads.DISPLAY_NAME, file.getName());
            v.put(android.provider.MediaStore.Downloads.MIME_TYPE, "application/octet-stream");
            v.put(android.provider.MediaStore.Downloads.RELATIVE_PATH, android.os.Environment.DIRECTORY_DOWNLOADS);
            android.net.Uri uri = getContentResolver().insert(android.provider.MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            try (java.io.InputStream in = new java.io.FileInputStream(file);
                 java.io.OutputStream out = uri == null ? null: getContentResolver().openOutputStream(uri)) {
                if (out == null) throw new java.io.IOException("MediaStore");
                byte[] buf = new byte[1 << 16];
                for (int n; (n = in.read(buf)) > 0; ) out.write(buf, 0, n);
                result = "Сырой скан сохранён в Загрузки";
            }
            catch (java.io.IOException e) {
                if (uri != null) getContentResolver().delete(uri, null, null);
                result = "Не удалось сохранить: " + e.getMessage();
            }
            String message = result;
            runOnUiThread(() -> Toast.makeText(this, message, Toast.LENGTH_LONG).show());
        }, "raw-export").start();
    }
}
