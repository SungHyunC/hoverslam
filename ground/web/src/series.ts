// Column-oriented time series for uPlot, with a bounded length. Missing
// values are null (uPlot draws a gap); NaN would break its auto-ranging.

export type Value = number | null;

export class Series {
  readonly columns: Value[][];
  private readonly maxLen: number;

  constructor(columns: number, maxLen: number) {
    this.columns = Array.from({ length: columns }, () => []);
    this.maxLen = maxLen;
  }

  get length(): number {
    return this.columns[0]?.length ?? 0;
  }

  /** Appends a row; non-finite values become gaps. */
  push(row: number[]): void {
    this.columns.forEach((c, i) => {
      const v = row[i];
      c.push(v !== undefined && Number.isFinite(v) ? v : null);
    });
    if (this.length > this.maxLen) {
      const drop = this.length - this.maxLen;
      this.columns.forEach((c) => c.splice(0, drop));
    }
  }

  clear(): void {
    this.columns.forEach((c) => (c.length = 0));
  }
}
