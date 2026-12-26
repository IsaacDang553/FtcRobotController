package org.firstinspires.ftc.teamcode;

import java.io.*;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** One file per run, flushed periodically. A failure is surfaced, not silently ignored. */
final class LabCsv implements Closeable {
    final File file;
    private final BufferedWriter out;
    private final int columns;
    LabCsv(String prefix, String header) throws IOException {
        columns=header.split(",",-1).length;
        File dir=AppUtil.ROBOT_DATA_DIR;
        if(!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create data directory");
        file=File.createTempFile(prefix+"-", ".csv", dir);
        out=new BufferedWriter(new FileWriter(file));
        out.write(header); out.newLine(); out.flush();
    }
    void row(Object... values) throws IOException {
        if(values.length>columns) throw new IOException("CSV row exceeds header");
        for(int i=0;i<columns;i++) {
            if(i>0) out.write(',');
            Object v=i<values.length?values[i]:null;
            if(v instanceof Integer || v instanceof Long) { out.write(v.toString()); }
            else if(v instanceof Number) {
                double d=((Number)v).doubleValue();
                if(Double.isFinite(d)) out.write(String.format(Locale.US,"%.6f",d));
            } else if(v!=null) {
                out.write('"'); out.write(v.toString().replace("\"","\"\"")); out.write('"');
            }
        }
        out.newLine();
    }
    void flush() throws IOException {out.flush();}
    @Override public void close() throws IOException {out.close();}
}
