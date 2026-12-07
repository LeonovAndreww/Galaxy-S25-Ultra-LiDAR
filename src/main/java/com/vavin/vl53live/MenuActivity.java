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
        Button normal = new Button(this);
        normal.setAllCaps(false);
        normal.setText("Обычное сканирование");
        root.addView(normal, new LinearLayout.LayoutParams(-1, dp(56)));
        CheckBox assist = new CheckBox(this);
        assist.setId(0x10010001);
        assist.setText("Использовать нейросеть для помощи LiDAR");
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
}
